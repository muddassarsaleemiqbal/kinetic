//! A frosted heated windscreen, whole and cracked.

use super::*;
use kn_units::{KilogramsPerSquareMeterSecond, MetersPerSecond, Pascals};
use kn_weather_radiation::ground::Surroundings;
use kn_weather_radiation::moist::vapour;
use kn_weather_synoptic::PrecipKind;

/// A windscreen after a clear night at −6 °C, and the morning after it.
fn frosted() -> (Heated, Meets, Kelvin) {
    let air = Kelvin::from_celsius(-6.0).unwrap();
    let around = Surroundings {
        sunlight: WattsPerSquareMeter::new(0.0),
        longwave: WattsPerSquareMeter::new(200.0),
        air,
        vapour: vapour(air, 0.95),
        pressure: Pascals::new(101_325.0),
        wind: MetersPerSecond::new(1.0),
        rain: KilogramsPerSquareMeterSecond::new(0.0),
    };
    let meets = Meets {
        around,
        falls: (PrecipKind::None, KilogramsPerSquareMeterSecond::new(0.0)),
        speed: MetersPerSecond::new(0.0),
    };
    let mut glass = Heated::new(Radians::new(0.96), air);
    (0..600).for_each(|_| glass.step(&meets, (air, BATTERY), Seconds::new(60.0)));
    (glass, meets, air)
}

const BATTERY: Volts = Volts::new(12.3);

/// Whole it draws `12.3 / (0.16 + 0.012)` = 71.5 A, and in its relay's six minutes, at 660 W/m², it clears a night's frost, which a cold cab
/// alone does not.
#[test]
fn it_clears_the_nights_frost_in_minutes() {
    let (mut glass, meets, air) = frosted();
    let before = glass.clear();
    assert!(before.iter().all(|&c| c < 0.8) && glass.power(BATTERY).value() == 0.0, "{before:?}");
    glass.press();
    let (_, amps) = glass.draws(BATTERY);
    assert!((amps.value() - 12.3 / 0.172).abs() < 0.01, "{amps:?}");
    glass.step(&meets, (air, BATTERY), Seconds::new(400.0));
    let after = glass.clear();
    println!("{before:.2?} {after:.2?}, {:.2} Ah", glass.drawn());
    assert!(!glass.on() && after.iter().all(|&c| c > 0.8));
    assert!((glass.drawn() - amps.value() * 0.1).abs() < 0.01);
}

/// Cracked by 100 J a third of the way across, two fifths of its wires are cut: that part stays white from top to bottom and the rest clears;
/// it draws less, and drives what is left a little harder. A blow of 3 J does nothing.
#[test]
fn a_crack_leaves_a_white_strip() {
    let (mut glass, meets, air) = frosted();
    glass.strike(3.0, 0.5);
    assert!(glass.whole() == 1.0 && glass.pane.pane == Pane::Intact);
    glass.strike(100.0, 0.35);
    assert!((glass.whole() - 0.6).abs() < 1e-9, "{}", glass.whole());
    glass.press();
    let (across, amps) = glass.draws(BATTERY);
    assert!((amps.value() - 12.3 / (0.16 / 0.6 + 0.012)).abs() < 0.01 && across.value() > 11.7, "{across:?} {amps:?}");
    glass.step(&meets, (air, BATTERY), Seconds::new(360.0));
    let c = glass.clear();
    println!("{c:.2?}");
    assert!(c[2] < 0.3 && c[3] < 0.3 && c[0] > 0.8 && c[5..].iter().all(|&c| c > 0.8), "{c:?}");
}
