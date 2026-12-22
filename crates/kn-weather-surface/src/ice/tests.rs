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

/// 20 g/m² of salt on half a millimetre of ice at −6 °C: on a skin whose heat is without end the brine ends at 6/66 of salt by
/// weight, `0.02 (66/6 − 1)` = 0.2 kg/m² of it water. On 44 kJ/(m²·K) of road the ice that melts takes its heat from the
/// skin, `c ΔT = L w`, and the brine stands at its own freezing point; settled again, nothing moves. At −12 °C, past the ten
/// kelvin salt is good for, all of it freezes.
#[test]
fn salt_melts_ice_until_its_brine_freezes_no_more() {
    let film =
        Film { ice: KilogramsPerSquareMeter::new(0.5), salt: KilogramsPerSquareMeter::new(0.02), ..Film::default() };
    let at = |celsius: f64| Kelvin::new(FREEZING + celsius).unwrap();
    let mut endless = film;
    let _ = endless.settle(at(-6.0), JoulesPerSquareMeterKelvin::new(1e12));
    assert!((endless.water.value() - 0.2).abs() < 1e-6, "{endless:?}");
    let road = JoulesPerSquareMeterKelvin::new(44_000.0);
    let mut brine = film;
    let skin = brine.settle(at(-6.0), road);
    let (water, fell) = (brine.water.value(), -6.0 - (skin.value() - FREEZING));
    assert!((water * 3.34e5 - fell * 44_000.0).abs() < 1e-6 && water > 0.1, "{brine:?}, {fell} K colder");
    assert!(
        (skin.value() - brine.freezing_point().value()).abs() < 1e-9 && (water + brine.ice.value() - 0.5).abs() < 1e-12
    );
    let mut again = brine;
    let after = again.settle(skin, road);
    assert!((again.water.value() - water).abs() < 1e-12 && (after.value() - skin.value()).abs() < 1e-9);
    let mut hard = brine;
    let _ = hard.settle(at(-12.0), road);
    assert!(hard.water.value() == 0.0 && (hard.ice.value() - 0.5).abs() < 1e-12, "{hard:?}");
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
