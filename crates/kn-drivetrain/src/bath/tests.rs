use super::*;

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
