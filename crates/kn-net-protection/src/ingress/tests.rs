use kn_units::{KilogramsPerSquareMeter, Meters, MetersPerSecond, Radians, Seconds, SquareMeters};

use super::{Enclosure, Live, Proof, RIVER, SEA, Wet};

/// A wall-hung site distribution board, 0.3 m high, its door facing sideways: 24 terminals, each with paths to earth twice as
/// wide as they are long.
fn board(proof: Proof) -> Enclosure {
    let live = Live { height: Meters::new(0.1), area: SquareMeters::new(2e-3), paths: 48.0 };
    let size = (SquareMeters::new(0.02), Meters::new(0.3));
    let sideways = Radians::new(core::f64::consts::FRAC_PI_2);
    Enclosure::new(proof, size, SquareMeters::new(1e-4), sideways, live)
}

/// 36 mm/h, driven by the wind to fall `degrees` from upright.
fn rain(degrees: f64) -> Wet {
    let slant = Radians::new(degrees.to_radians());
    Wet { rain: MetersPerSecond::new(1e-5), slant, ..Wet::default() }
}

/// Its door off, driven rain at 45° puts 36 mm/h on its face: a film of `(3 · 1e-6 · 1e-5 · 0.3 / 9.80665)^(1/3)` = 97.2 µm, and
/// over 48 paths of 0.05 S/m 0.233 mS: 54 mA at 230 V, past the 30 mA device that guards a site. A minute after the rain it
/// has drained to 22.0 µm. Rain that falls upright passes the doorway by, and a shut door keeps out what its numeral says.
#[test]
fn a_board_with_its_door_off_leaks_in_driving_rain() {
    let second = Seconds::new(1.0);
    let mut open = Enclosure { open: true, ..board(Proof::Spray) };
    open.step(&rain(0.0), second);
    assert!(open.leak(RIVER).value() < 1e-12);
    open.step(&rain(45.0), second);
    assert!((open.film().value() - 97.17e-6).abs() < 0.02e-6, "{open:?}");
    let current = 230.0 * open.leak(RIVER).value();
    assert!((current - 53.6e-3).abs() < 0.1e-3, "{current} A");
    open.step(&Wet::default(), Seconds::new(60.0));
    assert!((open.film().value() - 22.0e-6).abs() < 0.1e-6, "{open:?}");
    open.step(&Wet { drying: MetersPerSecond::new(1e-7), ..Wet::default() }, Seconds::new(300.0));
    assert!(open.film().value() <= 0.0);
    for (proof, slant, wet) in [(3, 45.0, false), (2, 45.0, true), (2, 10.0, false), (0, 10.0, true), (4, 85.0, false)]
    {
        let mut shut = board(Proof::numeral(proof));
        shut.step(&rain(slant), second);
        assert_eq!(shut.film().value() > 0.0, wet, "IPx{proof} at {slant}°");
    }
}

/// A winter's road salt, 0.05 mg/cm², under a driven drizzle of 0.36 mm/h: a film of 20.9 µm holds 23.9 kg/m³, 3.82 S/m, and
/// leaks 0.90 A at 230 V where a clean board leaks 12 mA, a third of what its device trips at. The drizzle changes that film
/// every 209 s; 36 mm/h, whose film is 97.2 µm, every 9.7 s, so a minute of it leaves two thousandths of the salt.
#[test]
fn a_drizzle_over_road_salt_leaks_and_a_downpour_washes_it_off() {
    let salt = KilogramsPerSquareMeter::new(5e-4);
    let drizzle = Wet { rain: MetersPerSecond::new(1e-7), ..rain(45.0) };
    let amps = |b: &Enclosure| 230.0 * b.leak(RIVER).value();
    let mut clean = Enclosure { open: true, ..board(Proof::Spray) };
    let mut salted = Enclosure { salt, ..clean };
    let second = Seconds::new(1.0);
    clean.step(&drizzle, second);
    salted.step(&drizzle, second);
    assert!((amps(&clean) - 11.6e-3).abs() < 0.1e-3 && (amps(&salted) - 0.89).abs() < 0.01, "{}", amps(&salted));
    for _ in 0..60 {
        salted.step(&rain(45.0), second);
    }
    assert!((amps(&salted) - 53.6e-3).abs() < 5e-3, "{} A, {:?}", amps(&salted), salted.salt);
}

/// Stood in 0.2 m of water it fills by its gaps in `2 F √h / (C_d A √(2g))` = 67.3 s, half way up its square root in half of
/// that; its live parts go under at 0.1 m, and a sealed box takes in none until the water is deeper than its seal stands.
#[test]
fn a_flooded_box_fills_by_its_gaps() {
    let flood = |deep: f64| Wet { depth: Meters::new(deep), ..Wet::default() };
    let mut box_ = board(Proof::Splash);
    for _ in 0..336 {
        box_.step(&flood(0.2), Seconds::new(0.1));
    }
    assert!((box_.level().value() - 0.15).abs() < 2e-4 && box_.drowned(), "{box_:?}");
    box_.step(&flood(0.2), Seconds::new(34.0));
    assert!((box_.level().value() - 0.2).abs() < 1e-9, "{box_:?}");
    box_.step(&flood(0.0), Seconds::new(70.0));
    assert!(box_.level().value() < 1e-9, "{box_:?}");
    let mut sealed = board(Proof::numeral(7));
    sealed.step(&flood(0.9), Seconds::new(600.0));
    assert!(sealed.level().value() <= 0.0);
    sealed.step(&flood(1.1), Seconds::new(600.0));
    assert!(sealed.drowned());
}

/// A battery's post and clamp, 20 cm², under water pass `σ √(4π A)`: at 12.6 V the sea takes 10.0 A and a river 0.10.
#[test]
fn the_sea_drains_a_battery_a_hundred_times_faster_than_a_river() {
    let mut tray = board(Proof::None);
    tray.step(&Wet { depth: Meters::new(0.5), ..Wet::default() }, Seconds::new(3600.0));
    let amps = |water: f64| 12.6 * tray.leak(water).value();
    assert!((amps(SEA) - 9.99).abs() < 0.01 && (amps(RIVER) - 0.0999).abs() < 1e-4, "{} {}", amps(SEA), amps(RIVER));
}
