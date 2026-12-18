//! HYDW-08b: a 4 m wide tank, half full of a 2 m depth, against Abramson's first frequency, the level surface at a
//! steady heel, and the closed-form response when rolled at its own sloshing period.

use kn_math::det;
use kn_units::{Meters, MetersPerSecondSquared, Radians, RadiansPerSecondSquared, Seconds};

use super::{DAMPING, Motion, Slosh};

const G: f64 = 9.806_65;

fn tank() -> Slosh {
    Slosh::new(Meters::new(4.0), Meters::new(1.0), DAMPING)
}

fn gravity() -> MetersPerSecondSquared {
    MetersPerSecondSquared::new(G)
}

fn close(a: f64, b: f64, tolerance: f64) -> bool {
    (a - b).abs() <= tolerance * b.abs()
}

#[test]
fn the_first_mode_has_abramsons_frequency() {
    let k = core::f64::consts::PI / 4.0;
    let hand = det::sqrt(G * k * det::tanh(k));
    let omega = tank().frequency(gravity());
    assert!(close(omega, hand, 1e-12), "{omega} against {hand}");
    assert!(
        close(2.0 * core::f64::consts::PI / omega, 2.795_7, 1e-4),
        "period {}",
        2.0 * core::f64::consts::PI / omega
    );
}

#[test]
fn held_at_a_heel_the_mode_settles_on_the_level_surface() {
    let mut slosh = tank();
    let heel = Radians::new(0.1);
    let motion = Motion { roll: heel, ..Motion::default() };
    for _ in 0..3600 {
        slosh.step(motion, gravity(), Seconds::new(1.0 / 60.0));
    }
    let (amplitude, level) = (slosh.amplitude().value(), slosh.level(heel).value());
    assert!(close(amplitude, level, 1e-5), "{amplitude} against {level}");
    assert!(slosh.shift(heel).value().abs() < 1e-6, "{:?}", slosh.shift(heel));
}

#[test]
fn rolled_at_its_sloshing_period_the_surface_swings_two_and_a_half_times_further() {
    // Rolled about its free surface's centre, θ = Θ sin ω₁t: the steady amplitude is c₁ Θ (1 − 2T) / (2ζ), the
    // gravity tilt and the roll's own turning partly cancelling. With ζ = 0.1 that is 2.55 times the level share.
    let mut slosh = tank();
    let omega = slosh.frequency(gravity());
    let (big, dt) = (0.05, 1.0 / 60.0);
    let kh = core::f64::consts::PI / 4.0;
    let turn = 2.0 * det::tanh(0.5 * kh) * det::tanh(kh);
    let reach = 16.0 / (core::f64::consts::PI * core::f64::consts::PI);
    let hand = reach * big * (1.0 - turn) / (2.0 * DAMPING);
    let mut most: f64 = 0.0;
    for step in 0..6000_u32 {
        let t = (f64::from(step) + 0.5) * dt;
        let roll = big * det::sin(omega * t);
        let motion = Motion {
            roll: Radians::new(roll),
            roll_acceleration: RadiansPerSecondSquared::new(-omega * omega * roll),
            ..Motion::default()
        };
        slosh.step(motion, gravity(), Seconds::new(dt));
        if step >= 5600 {
            most = most.max(slosh.amplitude().value().abs());
        }
    }
    assert!(close(most, hand, 0.01), "{most} against {hand}");
    let amplification = most / (reach * big);
    assert!((2.0..=3.0).contains(&amplification), "{amplification}");
}
