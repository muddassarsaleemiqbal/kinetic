//! PER-15's metabolic rates against Pandolf's and the ACSM equation's hand calculations.

use kn_units::{Kilograms, Meters, MetersPerSecond, NewtonMeters, Watts};

use super::{Posture, Surface, isometric, locomotion, running, total, walking};

const BODY: Kilograms = Kilograms::new(80.0);
const JERRYCAN: Kilograms = Kilograms::new(20.0);

/// PER-15 (a) and (b): an 80 kg person carrying 20 kg at 1.2 m/s costs 348.5 W on flat asphalt and 1,277.3 W up a
/// 10 % muddy slope (`η = 1.8`), within 0.5 %.
#[test]
fn per_15_pandolf_load_carriage() {
    let v = MetersPerSecond::new(1.2);
    let flat = walking(BODY, JERRYCAN, v, 0.0, Surface::Paved.factor()).value();
    let mud = walking(BODY, JERRYCAN, v, 0.10, Surface::Bog.factor()).value();
    eprintln!("flat {flat:.2} W, muddy slope {mud:.2} W");
    assert!((flat - 348.5).abs() <= 0.005 * 348.5, "{flat}");
    assert!((mud - 1_277.3).abs() <= 0.005 * 1_277.3, "{mud}");
    assert!((flat - 348.5).abs() < 1e-9 && (mud - 1_277.3).abs() < 1e-9);
}

/// The ACSM running equation: 2.4 m/s is 144 m/min, VO₂ = 32.3 ml/(kg·min), 901.0 W for 80 kg at 5 kcal a litre;
/// 5.2 m/s is 65.9 ml/(kg·min), 1,838.2 W. Running takes over above 2.2 m/s.
#[test]
fn acsm_running() {
    let jog = running(BODY, Kilograms::new(0.0), MetersPerSecond::new(2.4), 0.0, 1.0).value();
    let sprint = running(BODY, Kilograms::new(0.0), MetersPerSecond::new(5.2), 0.0, 1.0).value();
    let jog_hand = 32.3 * 80.0 / 1_000.0 * 20_920.0 / 60.0;
    let sprint_hand = 65.9 * 80.0 / 1_000.0 * 20_920.0 / 60.0;
    eprintln!("jog {jog:.1} W, sprint {sprint:.1} W");
    assert!((jog - jog_hand).abs() < 1e-9, "{jog} {jog_hand}");
    assert!((sprint - sprint_hand).abs() < 1e-9);
    let at = |v: f64| locomotion(BODY, Kilograms::new(0.0), MetersPerSecond::new(v), 0.0, 1.0).value();
    assert!((at(2.2) - walking(BODY, Kilograms::new(0.0), MetersPerSecond::new(2.2), 0.0, 1.0).value()).abs() < 1e-12);
    assert!((at(2.4) - jog).abs() < 1e-12);
    // A brisk walk of 1.8 m/s is about 509 W, below 820 W of critical power (§1.1).
    let brisk = at(1.8);
    assert!((brisk - 508.8).abs() < 0.1, "{brisk}");
}

/// Snow's factor grows with the boot's sinkage and stops at 3.5; the ground's factors are Pandolf's.
#[test]
fn terrain_factors() {
    assert!((Surface::Snow { depth: Meters::new(0.10) }.factor() - 2.12).abs() < 1e-12);
    assert!((Surface::Snow { depth: Meters::new(0.50) }.factor() - 3.5).abs() < 1e-12);
    assert!((Surface::Sand.factor() - 2.1).abs() < 1e-12);
    // Down a slope costs what the flat does, never less.
    let v = MetersPerSecond::new(1.4);
    let down = walking(BODY, JERRYCAN, v, -0.2, 1.0);
    assert_eq!(down, walking(BODY, JERRYCAN, v, 0.0, 1.0));
}

/// Rest, locomotion and arm work combine: standing still is Pandolf's 1.5 W (120 W for 80 kg), above the 100 W
/// floor; seated arm work at 20 W mechanical costs 80 W on top of the 85 W seated rest.
#[test]
fn rest_and_work() {
    let still = walking(BODY, Kilograms::new(0.0), MetersPerSecond::new(0.0), 0.0, 1.0);
    let standing = total(Posture::Standing, still, Watts::new(0.0), Watts::new(0.0)).value();
    assert!((standing - 120.0).abs() < 1e-12);
    let seated = total(Posture::Seated, Watts::new(0.0), Watts::new(20.0), Watts::new(0.0)).value();
    assert!((seated - 165.0).abs() < 1e-12, "{seated}");
    let holding = total(Posture::Seated, Watts::new(0.0), Watts::new(0.0), isometric(NewtonMeters::new(60.0)));
    assert!((holding.value() - (85.0 + 0.4 * 60.0 * 4.0)).abs() < 1e-12);
}
