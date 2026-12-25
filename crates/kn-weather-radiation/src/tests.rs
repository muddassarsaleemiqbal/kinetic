//! WTH-07 to WTH-10 and WTH-11's daily sunlight against their hand values (`weather-radiation.md` §5.1).

use kn_units::{
    Kelvin, KilogramsPerSquareMeter, Meters, Pascals, Radians, Seconds, WattsPerSquareMeter, WattsPerSquareMeterKelvin,
};

use crate::air::{air_mass, extraterrestrial};
use crate::clear::{Irradiance, clear_sky};
use crate::cloud::{CloudLayer, through};
use crate::moist::{saturation, vapour};
use crate::sky::{black_body, clear_emissivity, cloud_share, emissivity, longwave};
use crate::sun::{EPOCH, Place, Sun, coordinates, geometric};
use crate::{Exposure, Plane};

fn close(actual: f64, expected: f64, tolerance: f64) -> bool {
    (actual / expected - 1.0).abs() <= tolerance
}

fn degrees(value: f64) -> Radians {
    Radians::new(value.to_radians())
}

fn sea_level() -> Pascals {
    Pascals::new(101_325.0)
}

fn watts(value: f64) -> WattsPerSquareMeter {
    WattsPerSquareMeter::new(value)
}

fn celsius(value: f64) -> Kelvin {
    Kelvin::from_celsius(value).unwrap_or(Kelvin::STANDARD_AMBIENT)
}

/// WTH-07: noon at 50° N with the sun at +23.44°, 0° and −23.44° declination stands at zenith 26.56°, 50° and 73.44°,
/// due south, through Kasten–Young air masses 1.1174, 1.5534 and 3.4712.
#[test]
fn wth_07_noon_zenith_azimuth_and_air_mass_across_the_seasons() {
    for (declination, zenith, mass) in [(23.44, 26.56, 1.1174), (0.0, 50.0, 1.5534), (-23.44, 73.44, 3.4712)] {
        let (z, azimuth) = geometric(degrees(50.0), degrees(declination), Radians::new(0.0));
        assert!((z.value().to_degrees() - zenith).abs() < 0.02, "zenith {}", z.value().to_degrees());
        assert!((azimuth.value().to_degrees() - 180.0).abs() < 0.02);
        let m = air_mass(z, sea_level()).unwrap_or(0.0);
        assert!(close(m, mass, 1e-3), "air mass {m}");
    }
}

/// Meeus's example 25.a: on 1992 October 13.0 the sun's apparent longitude is 199.90895° and its declination
/// −7.78507°.
#[test]
fn the_solar_coordinates_match_meeus_example_25a() {
    let sun = coordinates(2_448_908.5);
    assert!((sun.longitude.value().to_degrees() - 199.908_95).abs() < 1e-4);
    assert!((sun.declination.value().to_degrees() + 7.785_07).abs() < 1e-4);
}

/// WTH-08: at summer noon at 50° N under Linke turbidity 3 and 1,316.1 W/m² above the air, Ineichen–Perez gives
/// 908.5 W/m²; a south-facing 30° panel under 800 W/m² global, 750 direct and 130 diffuse with albedo 0.2 gets
/// 880.7 W/m² isotropically and 895.0 W/m² by HDKR; a full overcast of stratus takes the direct beam away and leaves
/// more than 100 W/m² diffuse.
#[test]
fn wth_08_clear_sky_tilted_panel_and_overcast() {
    let zenith = degrees(26.56);
    let mass = air_mass(zenith, sea_level());
    let clear = clear_sky(zenith, mass, Meters::new(0.0), 3.0, watts(1_316.1));
    assert!(close(clear.global.value(), 908.5, 2e-3), "GHI {}", clear.global.value());

    let sky = Irradiance { global: watts(800.0), direct: watts(750.0), diffuse: watts(130.0) };
    let panel = Plane { tilt: degrees(30.0), incidence: libm::cos(3.44_f64.to_radians()), albedo: 0.2, lit: 1.0 };
    assert!(close(panel.isotropic(sky).value(), 880.7, 2e-3), "isotropic {}", panel.isotropic(sky).value());
    let hdkr = panel.hdkr(sky, libm::cos(zenith.value()), watts(1_316.1)).value();
    assert!(close(hdkr, 895.04, 2e-3), "HDKR {hdkr}");

    let stratus = CloudLayer { cover: 1.0, water: KilogramsPerSquareMeter::new(0.1) };
    let overcast = through(clear, zenith, &[stratus, CloudLayer::default(), CloudLayer::default()]);
    assert!(overcast.direct.value() < 1e-3, "DNI {}", overcast.direct.value());
    assert!(overcast.diffuse.value() > 100.0, "DHI {}", overcast.diffuse.value());
}

/// WTH-09: at 20 °C and 14.00 hPa the clear sky's emissivity is 0.8030, its longwave 336.3 W/m² and the net
/// −82.5 W/m²; under a full low overcast the sky is a black body at the air's temperature and the net is nil.
#[test]
fn wth_09_sky_longwave_clear_and_overcast() {
    let air = celsius(20.0);
    let clear = clear_emissivity(Pascals::new(1_400.0), air);
    assert!(close(clear, 0.8030, 2e-3), "emissivity {clear}");
    let down = longwave(clear, air).value();
    assert!(close(down, 336.3, 2e-3) && close(down - black_body(air).value(), -82.5, 2e-3), "down {down}");
    let low = CloudLayer { cover: 1.0, water: KilogramsPerSquareMeter::new(0.1) };
    let overcast = emissivity(clear, cloud_share(&[low, CloudLayer::default(), CloudLayer::default()]));
    assert!((overcast - 1.0).abs() < 1e-12);
    assert!((longwave(overcast, air).value() - black_body(air).value()).abs() < 1e-9);
}

/// WTH-10: a black roof (α 0.85, ε 0.90, h 10) in 900 W/m² at 30 °C under 350 W/m² of sky settles at 68.48 °C; the
/// same kind of roof (ε 0.92) on a clear night at 2 °C and 70 % humidity settles at −4.36 °C, below freezing.
#[test]
fn wth_10_parked_roof_in_sun_and_on_a_clear_night() {
    let h = WattsPerSquareMeterKelvin::new(10.0);
    let sunny = Exposure {
        absorptivity: 0.85,
        emissivity: 0.90,
        convection: h,
        sunlight: watts(900.0),
        longwave: watts(350.0),
        air: celsius(30.0),
    };
    assert!((sunny.equilibrium().to_celsius() - 68.48).abs() < 0.1, "{}", sunny.equilibrium().to_celsius());

    let air = celsius(2.0);
    let sky = longwave(clear_emissivity(vapour(air, 0.7), air), air);
    let night =
        Exposure { absorptivity: 0.85, emissivity: 0.92, convection: h, sunlight: watts(0.0), longwave: sky, air };
    assert!((night.equilibrium().to_celsius() + 4.36).abs() < 0.1, "{}", night.equilibrium().to_celsius());
    assert!(close(saturation(celsius(20.0)).value(), 2_333.4, 1e-3), "AERK at 20 °C");
}

/// WTH-11 (b): the sunlight above the air on a horizontal surface at 50° N, summed minute by minute through the March
/// equinox of 2026, matches Duffie & Beckman's closed form H₀ (eq. 1.10.3) for that day within 1 %.
#[test]
fn wth_11_a_days_sunlight_matches_the_closed_form() {
    let place = Place {
        latitude: degrees(50.0),
        longitude: Radians::new(0.0),
        pressure: sea_level(),
        temperature: Kelvin::STANDARD_AMBIENT,
    };
    let start = (2_461_119.5 - EPOCH) * 86_400.0;
    let mut summed = 0.0;
    for minute in 0..1_440_u32 {
        let sun = Sun::at(Seconds::new(start + 60.0 * f64::from(minute) + 30.0), &place);
        summed += extraterrestrial(sun.day_of_year()).value() * sun.cos_zenith().max(0.0) * 60.0;
    }
    let noon = Sun::at(Seconds::new(start + 43_200.0), &place);
    let (phi, delta) = (50.0_f64.to_radians(), noon.declination.value());
    let sunset = libm::acos(-libm::tan(phi) * libm::tan(delta));
    let shape = libm::cos(phi) * libm::cos(delta) * libm::sin(sunset) + sunset * libm::sin(phi) * libm::sin(delta);
    let hand = 86_400.0 * extraterrestrial(noon.day_of_year()).value() / core::f64::consts::PI * shape;
    assert!(close(summed, hand, 1e-2), "summed {summed} J/m², closed form {hand}");
}

/// On the June solstice of 2026 at 0° longitude the sun crosses due south a minute or two after 12:00 UTC (the
/// equation of time is about −1.7 minutes), at the zenith 50° − δ, refraction lifting it by under 0.01°, its direction
/// up and toward +z, the south.
#[test]
fn the_sun_crosses_the_meridian_at_solar_noon() {
    let place = Place {
        latitude: degrees(50.0),
        longitude: Radians::new(0.0),
        pressure: sea_level(),
        temperature: Kelvin::STANDARD_AMBIENT,
    };
    let midnight = (2_461_212.5 - EPOCH) * 86_400.0;
    let mut best = (f64::INFINITY, 0_u32, Sun::at(Seconds::new(midnight), &place));
    for second in 0..1_200_u32 {
        let sun = Sun::at(Seconds::new(midnight + 42_600.0 + f64::from(second)), &place);
        let off = (sun.azimuth.value().to_degrees() - 180.0).abs();
        if off < best.0 {
            best = (off, second, sun);
        }
    }
    let (_, second, noon) = best;
    assert!((600..=840).contains(&second), "the meridian at {second} s after 11:50");
    let expected = 50.0 - noon.declination.value().to_degrees();
    assert!((noon.zenith.value().to_degrees() - expected).abs() < 0.02, "zenith {}", noon.zenith.value().to_degrees());
    assert!(noon.direction()[2] > 0.0 && noon.direction()[1] > 0.8, "up and to the south: {:?}", noon.direction());
}

/// Haze by Ineichen's (2008) conversion against Kasten's (1996), `T = −(9.4 + 0.9 m) ln e^(−m (δ_cda + δ_w + δ_a)) / m` with `δ_cda = 0.235 m^−0.16 − 0.101` and `δ_w = 0.112 m^−0.55 w^0.34` at an air mass of 2: within an eighth on three
/// days. A dry winter day is a little over the design's 2.2 to 2.6, a humid summer one over 4.
#[test]
fn damp_summer_air_is_hazy() {
    use crate::clear::{haze_of, linke};
    let at = |celsius: f64, humidity: f64, season: f64| {
        let t = Kelvin::from_celsius(celsius).unwrap();
        let dense = crate::moist::vapour(t, humidity).value() / (461.5 * t.value()) * 1e3;
        let r = t.value() / 273.15;
        let water = 0.1 * dense * (0.4976 + 1.5265 * r + (13.6897 * r - 14.9188 * r.powi(3)).exp());
        let kasten = |m: f64| {
            let thick =
                0.235 * m.powf(-0.16) - 0.101 + 0.112 * m.powf(-0.55) * water.powf(0.34) + haze_of(season) * 0.78;
            (9.4 + 0.9 * m) * thick
        };
        (linke(Pascals::new(101_325.0), t, humidity, haze_of(season)), kasten(2.0), water)
    };
    let days = [at(0.0, 0.7, -1.0), at(12.0, 0.7, 0.0), at(28.0, 0.75, 1.0)];
    println!("{days:.2?}");
    assert!(days.iter().all(|(a, b, _)| (a / b - 1.0).abs() < 0.125), "{days:?}");
    assert!((2.2..2.8).contains(&days[0].0) && days[2].0 > 4.0, "{days:?}");
}

/// The light falls all the way to sunset, also in the clearest air, and in ordinary air with the sun 3° to 5° up it is within 12 W/m² of Kasten & Czeplak's (1980) measured 910 sin h − 30 W/m² for a clear sky.
#[test]
fn the_light_falls_all_the_way_to_sunset() {
    for hazy in [2.2, 3.0, 4.5] {
        let at = |up: f64| {
            let zenith = degrees(90.0 - up);
            clear_sky(zenith, air_mass(zenith, sea_level()), Meters::new(0.0), hazy, watts(1_361.0)).global.value()
        };
        let mut before = at(12.0);
        for step in 1..=120 {
            let now = at(12.0 - 0.1 * f64::from(step));
            assert!(now < before, "{hazy}: {now} after {before}");
            before = now;
        }
        if hazy == 3.0 {
            for up in [3.0_f64, 4.0, 5.0] {
                let measured = 910.0 * libm::sin(up.to_radians()) - 30.0;
                assert!((at(up) - measured).abs() < 12.0, "{up}° up: {} for {measured}", at(up));
            }
        }
    }
}

/// A panel in a building's shade gets the sky's dome and the ground's light, and none of the bright ring round the sun, which the building hides too.
#[test]
fn shade_hides_the_bright_ring_round_the_sun() {
    let sky = Irradiance { global: watts(800.0), direct: watts(750.0), diffuse: watts(130.0) };
    let panel = |lit| Plane { tilt: degrees(0.0), incidence: 0.8, albedo: 0.2, lit };
    let shaded = panel(0.0).hdkr(sky, 0.8, watts(1_361.0)).value();
    assert!(close(shaded, 130.0 * (1.0 - 750.0 / 1_361.0), 1e-9), "{shaded}");
    assert!(close(panel(1.0).hdkr(sky, 0.8, watts(1_361.0)).value(), 750.0 * 0.8 + 130.0, 1e-9));
}
