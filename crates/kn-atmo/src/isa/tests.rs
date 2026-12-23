//! ATMO-01 (ISO 2533:1975 Table 5) and the profile's edges (`air-water-atmosphere.md` §7.2).

use kn_units::{DeltaKelvin, Kelvin, Meters, Pascals};

use super::{
    EARTH_RADIUS, Inversion, R_DRY, SurfaceWeather, at_geopotential, density_altitude, geopotential, standard,
};

/// ATMO-01: the standard atmosphere at geopotential 0, 5 000, 11 000 and 15 000 m against ISO 2533's Table 5
/// (temperature, pressure, density; the speed of sound at sea level), within 0.01 %.
#[test]
fn atmo_01_the_standard_profile_matches_iso_2533() {
    let table = [
        (0.0, 288.15, 101_325.0, 1.225_00, Some(340.294)),
        (5_000.0, 255.65, 54_020.0, 0.736_12, None),
        (11_000.0, 216.65, 22_632.0, 0.363_92, None),
        (15_000.0, 216.65, 12_045.0, 0.193_67, None),
    ];
    let close = |got: f64, want: f64| ((got - want) / want).abs() <= 1e-4;
    for (h, t, p, rho, a) in table {
        let s = at_geopotential(h, SurfaceWeather::STANDARD);
        assert!(close(s.temperature.value(), t), "{h} m: {} K", s.temperature.value());
        assert!(close(s.pressure.value(), p), "{h} m: {} Pa", s.pressure.value());
        assert!(close(s.density.value(), rho), "{h} m: {} kg/m³", s.density.value());
        if let Some(a) = a {
            assert!(close(s.speed_of_sound.value(), a), "{h} m: {} m/s", s.speed_of_sound.value());
        }
    }
}

/// Geometric 5 000 m is geopotential `r_E h / (r_E + h)` = 4 996.07 m, and its inverse gives back the height, to 1 mm.
#[test]
fn geopotential_height_is_the_iso_2533_conversion() {
    let big_h = geopotential(Meters::new(5_000.0)).value();
    assert!((big_h - 4_996.070_27).abs() < 1e-3, "{big_h}");
    let back = EARTH_RADIUS * big_h / (EARTH_RADIUS - big_h);
    assert!((back - 5_000.0).abs() < 1e-6, "{back}");
}

/// Under a QNH of 1013.25 hPa + 10 hPa, the standard sea-level pressure stands at the height the standard troposphere
/// falls by 10 hPa, `(T₀ / L)(1 − (p₀ / QNH)^(R L / g₀))` = 82.76 m above sea level by hand (an altimeter's 8.3 m a
/// hPa); a 10 K warmer day keeps the stratosphere standard, 15 km at ISO's temperature, and its sea level 10 K warmer.
#[test]
fn weather_offsets_move_the_altimeter_and_taper_into_the_stratosphere() {
    let high = SurfaceWeather { pressure_offset: Pascals::new(1_000.0), ..SurfaceWeather::STANDARD };
    let (t0, l, r, g) = (288.15_f64, 0.0065_f64, super::R_DRY, super::G0);
    let want = (t0 / l) * (1.0 - (101_325.0_f64 / 102_325.0).powf(r * l / g));
    let p = at_geopotential(want, high).pressure.value();
    assert!((p - 101_325.0).abs() < 1e-6, "{p} Pa at {want} m");
    assert!((want - 82.76).abs() < 0.01, "{want}");
    let warm = SurfaceWeather { temperature_offset: DeltaKelvin::new(10.0), ..SurfaceWeather::STANDARD };
    assert!((at_geopotential(0.0, warm).temperature.value() - 298.15).abs() < 1e-9);
    let t15 = at_geopotential(15_000.0, warm).temperature.value();
    assert!((t15 - 216.65).abs() < 1e-9, "{t15}");
}

/// Below sea level the troposphere goes on (at −2 000 m: 301.15 K, more pressure and density than at sea level), and
/// far above 32 km the air thins to the density floor and stays finite.
#[test]
fn the_profile_extends_below_sea_level_and_thins_to_a_floor() {
    let deep = standard(Meters::new(-2_000.0), SurfaceWeather::STANDARD);
    let sea = standard(Meters::ZERO, SurfaceWeather::STANDARD);
    assert!(deep.pressure.value() > sea.pressure.value() && deep.density.value() > sea.density.value());
    let t = deep.temperature.value();
    assert!((t - (288.15 + 0.0065 * 2_000.0 * EARTH_RADIUS / (EARTH_RADIUS - 2_000.0))).abs() < 1e-9, "{t}");
    let space = standard(Meters::new(400_000.0), SurfaceWeather::STANDARD);
    assert!((space.density.value() - super::DENSITY_FLOOR).abs() < 1e-18, "{:?}", space);
    assert!(space.pressure.value().is_finite() && space.speed_of_sound.value().is_finite());
}

/// Density altitude (§1.2) undoes the standard atmosphere in each of its layers, and on a hot, damp afternoon at Denver
/// (84.0 kPa, 32 °C, 40 %) stands where the US National Weather Service's formula has it, `145,442 ft (1 − (17.326
/// P/T_v)^0.235)` with `P` in inches of mercury and `T_v` in degrees Rankine: 2,600 m against the field's 1,600 m.
#[test]
fn density_altitude_is_where_standard_air_is_as_thin() {
    for h in [-300.0, 0.0, 1_500.0, 9_000.0, 14_000.0, 25_000.0] {
        let back = density_altitude(at_geopotential(h, SurfaceWeather::STANDARD).density).value();
        assert!((back - h).abs() < 1e-6 * h.abs().max(1.0), "{h} m comes back as {back}");
    }
    let (t, p) = (305.15, 84_000.0);
    let air = crate::moist_air(Kelvin::new(t).unwrap(), Pascals::new(p), 0.4);
    let virtual_t = t * air.gas_constant / R_DRY;
    let nws = 145_442.16 * (1.0 - kn_math::det::pow(17.326 * (p / 3_386.39) / (virtual_t * 1.8), 0.235)) * 0.3048;
    let found = density_altitude(air.density).value();
    println!("density altitude {found:.0} m, the NWS's {nws:.0} m");
    assert!((found - nws).abs() < 15.0 && (2_500.0..2_700.0).contains(&nws), "{found} against {nws}");
}

/// Air 8 K colder on a valley's floor at 200 m, up to 350 m: at the floor it is that much under the open land's, half of it half way up, and none from the top on, where the pressure too is the open land's. Under it the
/// cold air weighs more: by hand `Δp / p = (g / R) ∫ ΔT / T² dH` = 0.034163 · 8 · 75 / 284.8² = 2.53e-4.
#[test]
fn cold_air_lies_under_warmer() {
    let open = SurfaceWeather::STANDARD;
    let inversion = Inversion { span: [200.0, 350.0].map(Meters::new), colder: DeltaKelvin::new(-8.0) };
    let night = SurfaceWeather { inversion, ..open };
    let apart = |h: f64| at_geopotential(h, night).temperature.value() - at_geopotential(h, open).temperature.value();
    assert!(
        (apart(200.0) + 8.0).abs() < 1e-9 && (apart(275.0) + 4.0).abs() < 1e-9 && (apart(100.0) + 8.0).abs() < 1e-9
    );
    assert!(at_geopotential(400.0, night) == at_geopotential(400.0, open));
    let [cold, warm] = [night, open].map(|w| at_geopotential(200.0, w).pressure.value());
    assert!(((cold / warm - 1.0) / 2.53e-4 - 1.0).abs() < 0.03, "{cold} against {warm}");
}
