//! The lip seal against the arithmetic its makers use, and against what kills one.

use kn_units::{Kelvin, RadiansPerSecond, Seconds};

use super::{LipSeal, LipSpec};

#[test]
fn a_50_mm_crankshaft_seal_costs_about_a_twentieth_of_a_newton_metre_and_19_w_at_3000_rpm() {
    let mut seal = LipSeal::new(LipSpec::SHAFT_50);
    let oil = Kelvin::from_celsius(90.0).unwrap_or(Kelvin::STANDARD_AMBIENT);
    let omega = RadiansPerSecond::new(3_000.0 * core::f64::consts::PI / 30.0);
    let torque = seal.turn(omega, oil, Seconds::new(1.0 / 240.0)).value();
    assert!((0.04..0.08).contains(&torque), "it costs {torque:.3} N·m");
    let r = seal.reading();
    assert!((12.0..28.0).contains(&r.watts), "it makes {:.0} W", r.watts);
    // The lip runs tens of degrees over the oil, not hundreds.
    assert!((20.0..60.0).contains(&(r.lip - 90.0)), "the lip ran {:.0} °C over the oil", r.lip - 90.0);
}

#[test]
fn a_lip_run_hot_hardens_and_begins_to_pass_while_the_same_seal_in_warm_oil_does_not() {
    let hours = |celsius: f64| {
        let mut seal = LipSeal::new(LipSpec::SHAFT_50);
        let oil = Kelvin::from_celsius(celsius).unwrap_or(Kelvin::STANDARD_AMBIENT);
        let omega = RadiansPerSecond::new(3_000.0 * core::f64::consts::PI / 30.0);
        let step = Seconds::new(60.0);
        let mut hours = 0.0;
        while hours < 20_000.0 && !seal.passing() {
            seal.turn(omega, oil, step);
            hours += 1.0 / 60.0;
        }
        hours
    };
    let (warm, hot) = (hours(80.0), hours(140.0));
    assert!(warm > 2_000.0, "in warm oil it passed after {warm:.0} h");
    assert!(hot < 0.05 * warm, "run hot it lasted {hot:.0} h of {warm:.0}");
}

#[test]
fn dirt_grooves_the_shaft_and_the_groove_alone_makes_the_seal_pass() {
    let mut seal = LipSeal::new(LipSpec::SHAFT_50);
    seal.dirt(1.0);
    let oil = Kelvin::from_celsius(70.0).unwrap_or(Kelvin::STANDARD_AMBIENT);
    let omega = RadiansPerSecond::new(1_500.0 * core::f64::consts::PI / 30.0);
    for _ in 0..20_000 {
        seal.turn(omega, oil, Seconds::new(60.0));
    }
    let r = seal.reading();
    assert!(r.groove > 0.1e-3, "it wore {:.3} mm", 1e3 * r.groove);
    assert!(r.hardened < 0.8, "it hardened {:.2}, so the groove is not what did it", r.hardened);
    assert!(r.passing, "it is not passing yet: {r:?}");
}
