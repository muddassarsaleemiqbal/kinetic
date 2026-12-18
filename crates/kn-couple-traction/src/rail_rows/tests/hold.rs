//! RL-L1: a wagon braked on a 2 % grade stands; after 10 s it may creep no more than `tyres.md` L3's 0.05 mm a minute
//! (`rail.md` §8), and its wheels carry its weight's normal part to 1e-3: each wheel's normal leans in by the
//! contact's 1:20 angle and the patches' sideways stiffness shares the weight with it, so the split is not exact.

use super::wagon::{BODY, SET, wagon};
use kn_rail::creep::Railhead;

const STEP: f64 = 1.0 / 240.0;

#[expect(clippy::as_conversions, reason = "test arithmetic: a whole count of steps from seconds")]
fn steps(seconds: f64) -> u32 {
    libm::round(seconds / STEP) as u32
}

#[test]
fn braked_wagon_stands_on_a_two_percent_grade() {
    let grade = 0.02;
    let mut w = wagon(grade, 0.0, Railhead::Dry);
    // The grade's pull is `M g sin θ`, 4.4 kN; each wheelset's brake holds 20 kN m, 87 kN at its rims.
    w.brake(20_000.0);
    for _ in 0..steps(10.0) {
        w.step();
    }
    let start = w.along();
    for _ in 0..steps(60.0) {
        w.step();
    }
    let drift = w.along() - start;
    let g = w.world.settings().gravity.length();
    let weight = (BODY + 2.0 * SET) * g / libm::sqrt(1.0 + grade * grade);
    let load = w.load();
    eprintln!("drift {:.6} mm a minute, load {load:.1} N against {weight:.1} N", drift * 1e3);
    assert!(drift.abs() < 0.05e-3, "drift {drift}");
    assert!((load - weight).abs() < 1e-3 * weight, "load {load} against {weight}");
}

/// A wagon coasting straight on its rails at 5 m/s, centred and square, slips across neither tread: a wheel rolling
/// on its own heading has no lateral creepage (Kalker 1990, §1.2). Measured where the step's rows acted, not a step's
/// travel behind them, so the wheel's spin adds no slip of its own.
#[test]
fn coasting_wagon_slips_nothing_across() {
    let mut w = wagon(0.0, 5.0, Railhead::Dry);
    for _ in 0..steps(0.5) {
        w.step();
    }
    for set in &w.sets {
        for [along, across] in set.slips() {
            assert!(across.value().abs() < 1e-3, "slip across {across:?}, along {along:?}");
        }
    }
}
