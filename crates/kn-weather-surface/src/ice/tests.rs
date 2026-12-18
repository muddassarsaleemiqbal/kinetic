//! WTH-14 (`weather-precip.md` §6.1): a road holding 0.5 mm of water cools to −3 °C. Unsalted it freezes to black
//! ice; salted to a freezing point of −8 °C it stays liquid. The skin is 2 cm of asphalt, 44 kJ/(m²·K), cooled at
//! 80 W/m² until it reaches −3 °C (freezing all 0.5 kg/m² takes 167 kJ/m², 35 minutes of that). How slippery the ice is
//! belongs to the tyre (`kn-tyre`), so the case checks the freeze state exactly. Then Jones's wire glaze: 5 mm/h of
//! freezing rain in a 5 m/s wind for an hour, W = 0.067 × 5^0.846 = 0.26146 g/m³ and
//! R = 1 / (0.9 π) × √(5² + (3.6 × 5 × 0.26146)²) = 2.4285 mm; in still air 5 / (0.9 π) = 1.7684 mm.

use kn_units::{JoulesPerSquareMeterKelvin, Kelvin, KilogramsPerSquareMeter, KilogramsPerSquareMeterSecond};
use kn_units::{MetersPerSecond, Seconds};

use super::{FREEZING, wire_glaze};
use crate::film::Film;

/// The film after a night cooling to −3 °C.
fn night(salt: f64) -> Film {
    let storage = JoulesPerSquareMeterKelvin::new(44_000.0);
    let mut film =
        Film { water: KilogramsPerSquareMeter::new(0.5), salt: KilogramsPerSquareMeter::new(salt), ..Film::default() };
    let mut skin = Kelvin::new(FREEZING + 1.0).unwrap();
    for _ in 0..180 {
        if skin.value() > FREEZING - 3.0 {
            let cooled = (skin.value() - 80.0 * 60.0 / storage.value()).max(FREEZING - 3.0);
            skin = Kelvin::new(cooled).unwrap();
        }
        skin = film.settle(skin, storage);
    }
    film
}

#[test]
fn wth_14_black_ice_and_salt() {
    let bare = night(0.0);
    assert!(bare.water.value() < 1e-12 && (bare.ice.value() - 0.5).abs() < 1e-12, "{bare:?}");
    let salted_point =
        Film { water: KilogramsPerSquareMeter::new(0.5), salt: KilogramsPerSquareMeter::new(0.069), ..Film::default() };
    assert!((salted_point.freezing_point().value() - (FREEZING - 8.0)).abs() < 0.01);
    let salted = night(0.069);
    assert!(salted.ice.value() == 0.0 && (salted.water.value() - 0.5).abs() < 1e-12, "{salted:?}");
}

#[test]
fn wth_14_jones_wire_glaze() {
    let rain = KilogramsPerSquareMeterSecond::new(5.0 / 3600.0);
    let hour = Seconds::new(3600.0);
    let windy = wire_glaze(rain, MetersPerSecond::new(5.0), hour).value() * 1000.0;
    assert!((windy - 2.4285).abs() / 2.4285 < 0.01, "{windy}");
    let still = wire_glaze(rain, MetersPerSecond::new(0.0), hour).value() * 1000.0;
    assert!((still - 1.7684).abs() / 1.7684 < 0.01, "{still}");
}
