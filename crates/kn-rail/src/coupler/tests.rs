//! The couplers' cycles against their hand values.

use kn_units::{Meters, MetersPerSecond, Newtons};

use super::{Draft, Knuckle, Stroke, TYPE_E};

/// The energy a spring takes in closing to `depth` and gives back opening, by the midpoint rule over its own force
/// (exact for its straight curves, and clear of the preload's step at the origin).
fn cycle(draft: &Draft, depth: f64) -> (f64, f64) {
    let mut stroke = Stroke::default();
    let n = 1000.0;
    let (mut taken, mut given, mut i) = (0.0, 0.0, 0.0);
    while i < n {
        let u = Meters::new(depth * (i + 0.5) / n);
        taken += draft.force(&mut stroke, u, MetersPerSecond::new(1.0)).value() * depth / n;
        i += 1.0;
    }
    let mut i = n;
    while i > 0.0 {
        let u = Meters::new(depth * (i - 0.5) / n);
        given += draft.force(&mut stroke, u, MetersPerSecond::new(-1.0)).value() * depth / n;
        i -= 1.0;
    }
    (taken, given)
}

/// A full cycle of an EN 15551 buffer (105 mm to 1,000 kN) gives back 35 % and dissipates 65 %; of an AAR draft gear
/// (82 mm from 100 to 2,000 kN), whose closing work is `(100 + 2000)/2 kN × 82 mm` = 86.1 kJ by hand, 70 %.
#[test]
fn friction_springs_dissipate_their_share() {
    let buffer =
        Draft { preload: Newtons::new(0.0), solid: Newtons::new(1.0e6), stroke: Meters::new(0.105), returned: 0.35 };
    let (taken, given) = cycle(&buffer, 0.105);
    assert!((1.0 - given / taken - 0.65).abs() < 1e-9, "{taken} {given}");

    let gear =
        Draft { preload: Newtons::new(100e3), solid: Newtons::new(2.0e6), stroke: Meters::new(0.082), returned: 0.30 };
    let (taken, given) = cycle(&gear, 0.082);
    assert!((taken - 86_100.0).abs() < 1e-6, "{taken}");
    assert!((1.0 - given / taken - 0.70).abs() < 1e-9);
}

/// A knuckle pair with 25 mm of slack is free inside it, meets its gear's 100 kN preload just past it either way,
/// pulling back against a pull and pushing back against a push.
#[test]
fn knuckle_slack_then_gear() {
    let gear =
        Draft { preload: Newtons::new(100e3), solid: Newtons::new(2.0e6), stroke: Meters::new(0.082), returned: 0.30 };
    let pair = Knuckle { slack: Meters::new(0.025), gear, shear: TYPE_E };
    let at = |x: f64, v: f64| pair.force(&mut Stroke::default(), Meters::new(x), MetersPerSecond::new(v)).value();
    assert!(at(0.02, 1.0).abs() < 1e-12 && at(-0.02, -1.0).abs() < 1e-12);
    assert!((at(0.025 + 1e-9, 1.0) + 100e3).abs() < 1.0);
    assert!((at(-0.025 - 1e-9, -1.0) - 100e3).abs() < 1.0);
    assert!(!pair.shears(Newtons::new(2.0e6)) && pair.shears(Newtons::new(2.3e6)));
}
