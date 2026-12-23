//! A centrifugal clutch against the arithmetic its makers size one by. What it does in a saw, ridden in a cut until
//! its lining burns, is the chainsaw bench's own test.

use kn_units::{NewtonMeters, RadiansPerSecond};

use super::CentrifugalSpec;

/// rev/min as rad/s.
fn rpm(n: f64) -> RadiansPerSecond {
    RadiansPerSecond::new(n * core::f64::consts::PI / 30.0)
}

#[test]
fn a_saws_clutch_takes_up_near_3800_rpm_and_carries_the_engine_four_times_over_at_full_speed() {
    let spec = CentrifugalSpec::CHAINSAW;
    let engages = spec.engages().value() * 30.0 / core::f64::consts::PI;
    assert!((3700.0..3900.0).contains(&engages), "takes up at {engages:.0} rev/min");
    // Nothing at idle, and nothing at all below where the shoes touch.
    assert_eq!(spec.carries(rpm(2800.0)), NewtonMeters::new(0.0));
    assert_eq!(spec.carries(rpm(3000.0)), NewtonMeters::new(0.0));
    // A 50 cm³ saw makes about 3 N·m; at its power speed the clutch must be well past that.
    let full = spec.carries(rpm(9000.0)).value();
    assert!(full > 12.0 && full < 18.0, "carries {full:.1} N·m at 9,000 rev/min");
    // The throw goes with the square of the speed, so twice the speed over the spring is four times the press.
    let (a, b) = (spec.press(rpm(6000.0)).value(), spec.press(rpm(12_000.0)).value());
    let throw = spec.mass.value() * spec.centre.value();
    let (ta, tb) = (throw * rpm(6000.0).value().powi(2), throw * rpm(12_000.0).value().powi(2));
    assert!(((b + spec.spring.value()) / (a + spec.spring.value()) - tb / ta).abs() < 1e-9);
}
