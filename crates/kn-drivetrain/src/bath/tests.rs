use super::*;
use kn_units::{JoulesPerKelvin, NewtonsPerMeter, WattsPerKelvin};

/// One wheel or one bearing on a shaft, in `litres` of oil at `cst`.
fn bath(wheels: Vec<Dipped>, bearings: Vec<Rolling>, litres: f64, cst: f64) -> OilBath {
    let mut line = Driveline::default();
    let shaft = line.shaft();
    let oil = (CubicMeters::new(litres * 1e-3), SquareMetersPerSecond::new(cst * 1e-6));
    OilBath::new(&mut line, shaft, (wheels, bearings), oil, 0.98)
}

/// A 30-tooth wheel of module 5 and 24 mm width, dipped 41 mm at 2,000 rpm in mineral oil of 46 mm²/s, was measured to lose 106 W and is
/// predicted 103.5 W by its authors (Changenet & Velex 2008); the vessel's volume, not given, makes it 108 to 92 W over 4 to 8 L.
#[test]
fn a_dipped_wheel_loses_what_was_measured() {
    let m = Meters::new;
    let wheel = Dipped { radius: m(0.075), width: m(0.024), teeth: 30.0, depth: m(0.041), turns: 1.0 };
    let rate = 2000.0 * core::f64::consts::PI / 30.0;
    let [small, large] = [4.0, 8.0].map(|l| bath(vec![wheel], vec![], l, 46.0).drags(rate).value() * rate);
    println!("{small:.0} W in 4 L, {large:.0} W in 8 L, against 106 W measured");
    assert!((90.0..120.0).contains(&small) && (90.0..120.0).contains(&large));
    // Behind a 2:1 step it turns half as fast, and its torque comes to the shaft halved.
    let slow = bath(vec![Dipped { turns: 0.5, ..wheel }], vec![], 8.0, 46.0).drags(2.0 * rate).value();
    assert!((slow - 0.5 * large / rate).abs() < 1e-12);
}

/// A tapered bearing of 60 mm mean diameter at 1,000 rpm in 100 mm²/s takes `10⁻⁷ · 6 · (10⁵)^⅔ · 60³` = 279 N·mm, less the 4.4 % its inlet
/// warms away, 267; in oil 150 times as thick 28 times 279, of which 47 % is left: 3.7 N·m.
#[test]
fn a_bearing_drags_by_palmgrens_moment() {
    let rate = 1000.0 * core::f64::consts::PI / 30.0;
    let at = |cst: f64| bath(vec![], vec![Rolling::tapered(Meters::new(0.060), 1.0)], 1.0, cst).drags(rate).value();
    println!("{:.4} and {:.3} N·m", at(100.0), at(15e3));
    assert!((at(100.0) - 0.267).abs() < 1e-3 && (at(15e3) - 3.70).abs() < 0.03);
}

/// With the oil let out the wheels stop churning and at last run dry, the smallest dip first.
#[test]
fn a_bath_let_down_churns_less_and_then_runs_dry() {
    let m = Meters::new;
    let wheel = |depth: f64| Dipped { radius: m(0.07), width: m(0.03), teeth: 40.0, depth: m(depth), turns: 1.0 };
    let mut b = bath(vec![wheel(0.05), wheel(0.01)], vec![], 6.0, 100.0);
    let full = b.drags(200.0).value();
    b.fill(0.8);
    let low = b.drags(200.0).value();
    assert!(!b.dry() && low < 0.9 * full && low > 0.0, "{low} of {full}");
    b.fill(0.1);
    assert!(b.dry() && b.drags(200.0).value() <= 0.0);
}

/// NASA's test pair (28 teeth on 88.9 mm, 6.35 mm wide), a kilogram each with its shaft's end beside it.
fn nasa() -> Inners {
    let (m, w) = (Meters::new, WattsPerKelvin::new);
    Inners::new(
        InnersSpec {
            heat: JoulesPerKelvin::new(1.4e3),
            gives: [w(200.0), w(4.0)],
            pinion: m(0.04445),
            width: m(0.00635),
            teeth: (28.0, 1.0),
            meets: Meets::PLAIN,
            bearings: (m(0.050), 1.0),
            span: (m(0.2), m(1.0)),
            stiffness: NewtonsPerMeter::new(1e8),
            locks: NewtonMeters::new(500.0),
        },
        Kelvin::from_celsius(90.0).unwrap(),
    )
}

/// The flash against ISO/TR 13989's own form of Blok's, `50 μ X_B w^¾ v^½ a^−¼` (N/mm, m/s, mm), `X_B = 0.51 √(u+1) |√(1+Γ) − √(1−Γ/u)| /
/// ((1+Γ)(u−Γ))^¼`, where one pair of teeth has all the load.
#[test]
fn flanks_flash_as_bloks_formula_has_them() {
    let (torque, rate) = (70.0, 1047.2);
    let tan = 20.0_f64.to_radians().tan();
    let end = ((44.45_f64 + 3.175) / (44.45 * 20.0_f64.to_radians().cos())).acosh().sinh();
    let along = (end / tan - 1.0) - 2.0 * core::f64::consts::PI / (28.0 * tan);
    let shape = 0.51 * 2.0_f64.sqrt() * ((1.0 + along).sqrt() - (1.0 - along).sqrt()).abs()
        / ((1.0 + along) * (1.0 - along)).powf(0.25);
    let load: f64 = torque / 0.04445 / 6.35;
    let v: f64 = rate * 0.04445;
    let iso = 50.0 * 0.05 * shape * load.powf(0.75) * v.sqrt() / 88.9_f64.powf(0.25);
    let tip = end / tan - 1.0;
    let shape =
        0.51 * 2.0_f64.sqrt() * ((1.0 + tip).sqrt() - (1.0 - tip).sqrt()) / ((1.0 + tip) * (1.0 - tip)).powf(0.25);
    let shared = 50.0 * 0.05 * shape * (load / 3.0).powf(0.75) * v.sqrt() / 88.9_f64.powf(0.25);
    let ours = nasa().flash(torque, rate);
    println!("{ours:.1} K, {iso:.1} alone and {shared:.1} shared by the published form");
    assert!((ours / iso.max(shared) - 1.0).abs() < 0.05);
}

/// NASA's gears at 10,000 rpm and 70 N·m with their oil cut failed after 2 to 10 minutes. These lose by dry friction what theirs did
/// (0.05 × 0.128 of the power oiled), scuff first and then weld.
#[test]
fn gears_without_oil_last_as_long_as_nasas_did() {
    let (torque, rate) = (70.0, 1047.2);
    let (mut gears, mut t, mut scuffed) = (nasa(), 0.0, None);
    let oiled = 0.05 * 0.128 * torque * rate;
    while !gears.seized() && t < 1200.0 {
        gears.step((torque, rate, gears.friction() * oiled), (363.15, true), 0.1);
        t += 0.1;
        if gears.scuffed() >= 1.0 {
            scuffed.get_or_insert(t);
        }
    }
    println!("scuffed all over by {scuffed:?} s, welded at {t:.0} s");
    assert!(scuffed.unwrap() < t && (60.0..600.0).contains(&t));
    // Oiled, the same pair settles a few kelvin over its case and stays whole.
    let mut sound = nasa();
    for _ in 0..6000 {
        sound.step((torque, rate, sound.friction() * oiled), (363.15, false), 0.1);
    }
    assert!(sound.scuffed() <= 0.0 && sound.temperature().value() < 370.0);
}
