use kn_math::{DQuat, DVec3};
use kn_units::{CubicMetersPerSecond, Kelvin, Seconds, SquareMeters, WattsPerKelvin, WattsPerSquareMeter};
use kn_weather_radiation::Irradiance;
use kn_weather_radiation::moist::vapour;

use super::{Cab, CabSpec, Controls};
use crate::soak::Day;

fn celsius(t: f64) -> Kelvin {
    Kelvin::from_celsius(t).unwrap()
}

/// A day of `air` °C with `wind` m/s and `light`, its direct, diffuse and global sunlight, W/m², the sun 60° up.
fn day(air: f64, wind: f64, light: [f64; 3], longwave: f64) -> Day {
    let sun = DVec3::new(0.3, 0.866, 0.4).normalize();
    let [direct, diffuse, global] = light.map(WattsPerSquareMeter::new);
    Day {
        sun: (sun, sun.y),
        sunlight: (Irradiance { global, direct, diffuse }, WattsPerSquareMeter::new(1_325.0)),
        longwave: WattsPerSquareMeter::new(longwave),
        air: (celsius(air), DVec3::X * wind),
        vapour: vapour(celsius(air), 0.9),
        ground: (celsius(air), 0.2),
    }
}

const PARKED: (DQuat, DVec3) = (DQuat::IDENTITY, DVec3::ZERO);

/// How far its air stands over the day's at the end of each of `minutes`, set as `set`, K.
fn rises<const N: usize>(day: &Day, spec: CabSpec, set: Controls, minutes: [f64; N]) -> [f64; N] {
    let mut cab = Cab::new(spec, day.air.0);
    cab.adjust(set);
    minutes.map(|m| {
        cab.stand(day, PARKED, Seconds::new(60.0 * m));
        cab.within().air.value() - day.air.0.value()
    })
}

/// A summer's early afternoon as McLaren's: 30 °C, a clear 850 W/m², a light wind. The shut cab's air stands 22 K over the day's after an hour, within the
/// spread of their sixteen days (5 K), most of it in the first half; a white roof takes a little off, and two open windows most.
#[test]
fn a_shut_cab_bakes_in_the_sun() {
    let sunny = day(30.0, 1.5, [870.0, 110.0, 850.0], 370.0);
    let white = CabSpec { roof: [2.2, 0.26, 0.90], ..CabSpec::PICKUP };
    let [half, hour] = rises(&sunny, CabSpec::PICKUP, Controls::default(), [30.0, 30.0]);
    let [pale] = rises(&sunny, white, Controls::default(), [60.0]);
    let open = Controls { open: SquareMeters::new(0.8), ..Controls::default() };
    let [aired] = rises(&sunny, CabSpec::PICKUP, open, [60.0]);
    assert!((hour - 22.0).abs() < 5.0 && half > 0.7 * hour, "{half} then {hour} K");
    assert!(pale < hour - 1.0 && pale > 0.6 * hour && aired < 0.6 * hour, "{pale} and {aired} against {hour} K");
}

/// Its heater by hand: 0.08 m³/s of −10 °C air carries 96.5 W/K and the coolant, at 85 °C, 600. With 100 W/K of core `NTU` = 1.036 and `C_r` = 0.161, `ε` =
/// 0.615 (Incropera & DeWitt, eq. 11.32), so 5.64 kW comes in, at 48.5 °C. The cab is past 15 °C in ten minutes, and a door left open undoes it.
#[test]
fn a_heater_warms_a_cab_off_the_engines_coolant() {
    let night = day(-10.0, 10.0, [0.0; 3], 220.0);
    let on = Controls {
        blower: CubicMetersPerSecond::new(0.08),
        coolant: Some((celsius(85.0), WattsPerKelvin::new(600.0))),
        people: 1,
        ..Controls::default()
    };
    let mut cab = Cab::new(CabSpec::PICKUP, night.air.0);
    cab.adjust(on);
    cab.stand(&night, PARKED, Seconds::new(1.0));
    assert!((cab.drawn().value() - 5_640.0).abs() < 25.0, "{:?}", cab.drawn());
    let [ten] = rises(&night, CabSpec::PICKUP, on, [10.0]);
    let [ajar] = rises(&night, CabSpec::PICKUP, Controls { open: SquareMeters::new(1.0), ..on }, [10.0]);
    assert!(ten > 25.0 && ajar < 0.6 * ten, "{ten} K, and {ajar} K with a door open");
}

/// By hand: a driver in a shut cab on a still night at 0 °C breathes out 45 W of vapour, 64.8 g an hour. The cab's air, 3.6 kg changed once an hour, carries
/// off 1.5 g/kg over the night's, 5 g, and holds as much; the other 54 g lie on its 3.1 m² of glass, 17.4 g/m², and nobody sees out past them. The heater on
/// full takes over half of that off in ten minutes and the rest within twenty.
#[test]
fn a_shut_cab_mists_over_and_its_heater_clears_it() {
    let night = day(0.0, 0.0, [0.0; 3], 315.0);
    let mut cab = Cab::new(CabSpec::PICKUP, night.air.0);
    cab.adjust(Controls { people: 1, ..Controls::default() });
    cab.stand(&night, PARKED, Seconds::new(3_600.0));
    let (lies, clear) = cab.within().mist;
    assert!((lies.value() - 17.4e-3).abs() < 1.5e-3 && clear < 0.3, "{lies:?} {clear} {:?}", cab.within());
    let on = Controls {
        blower: CubicMetersPerSecond::new(0.08),
        coolant: Some((celsius(85.0), WattsPerKelvin::new(600.0))),
        people: 1,
        ..Controls::default()
    };
    cab.adjust(on);
    let saved = cab.save().unwrap();
    cab.stand(&night, PARKED, Seconds::new(600.0));
    let after = cab.within();
    assert!(after.mist.0 < lies * 0.5 && after.humidity < 0.2, "{after:?}");
    let mut again = Cab::new(CabSpec::PICKUP, night.air.0);
    again.load(&saved, on).unwrap();
    again.stand(&night, PARKED, Seconds::new(600.0));
    assert_eq!(again.within(), after);
    cab.stand(&night, PARKED, Seconds::new(600.0));
    assert!(cab.within().mist.1 > 0.999, "{:?}", cab.within());
}

/// By hand, the sun 60° up and off its right front: 1.30 m² of glass and 1.91 m² of roof stand in its way, so 0.404 of 870 W/m² reaches the driver, who shows it
/// 0.208 of himself; and he sees 110 W/m² of sky through 0.32 of what is round him. `(0.208 · 352 + ½ · 0.32 · 110) · 0.51 · 0.737 / 6` = 5.7 K.
#[test]
fn the_sun_through_the_glass_warms_its_driver() {
    let sunny = day(30.0, 1.5, [870.0, 110.0, 850.0], 370.0);
    let cab = Cab::new(CabSpec::PICKUP, sunny.air.0);
    let worth = cab.sun(&sunny, DQuat::IDENTITY);
    assert!((worth - 5.7).abs() < 0.05, "{worth} K");
}
