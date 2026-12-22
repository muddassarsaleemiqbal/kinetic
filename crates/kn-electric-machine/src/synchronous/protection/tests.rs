//! The relays on two machines' textbook circuit: `E₁∠δ` behind `X′_d`, `E₂` behind the reactance beyond the terminals, no resistance.

use kn_math::Complex;
use kn_units::Seconds;

use super::super::machine::phase;
use super::super::tests::ac08;
use super::{Protection, Settings, Trip};

const DT: f64 = 1.0 / 240.0;

/// The relay's step with the two ends `delta` degrees apart.
fn apart(relay: &mut Protection, delta: f64) -> Option<Trip> {
    let mut p = ac08();
    p.xd1 = 0.25;
    let e = Complex::polar(1.0, delta.to_radians());
    let i = (e - Complex::real(1.0)) / Complex::new(0.0, 0.25 + Settings::DIESEL.beyond);
    let v = e - Complex::new(0.0, 0.25) * i;
    let set = |x: Complex, base: f64| core::array::from_fn(|k| (x * phase(k)).scale(base));
    relay.step(&p, (&set(v, p.phase_voltage()), &set(i, p.base_current())), Seconds::new(DT))
}

/// Turning at 2 Hz against the rest, from 30°, it trips as the ends pass 240°, where they are 120° apart again: to the step, 3°.
/// Turning the other way, as a set does that falls behind, at 240° the other way.
#[test]
fn a_slipping_machine_trips_as_it_leaves_the_far_side() {
    for way in [1.0, -1.0] {
        let mut relay = Protection::new(Settings::DIESEL);
        let mut delta = 30.0 * way;
        while apart(&mut relay, delta).is_none() && delta.abs() < 720.0 {
            delta += way * 360.0 * 2.0 * DT;
        }
        assert_eq!(relay.tripped(), Some(Trip::OutOfStep));
        assert!((delta.abs() - 240.0).abs() <= 3.0 + 1e-9, "tripped at {delta}°");
        relay.reset();
        assert_eq!(relay.tripped(), None);
    }
}

/// A swing out to 170° and back in step, a fault at its terminals for a quarter of a second, and a load coming and going do not trip it.
#[test]
fn a_swing_a_fault_and_a_load_do_not() {
    let mut relay = Protection::new(Settings::DIESEL);
    for k in 0..480 {
        let t = f64::from(k) * DT;
        assert_eq!(apart(&mut relay, 30.0 + 140.0 * (core::f64::consts::PI * t).sin().abs()), None);
    }
    let p = ac08();
    let three = |x: Complex, base: f64| core::array::from_fn(|k| (x * phase(k)).scale(base));
    let mut hold = |v: Complex, i: Complex, steps: u32| {
        for _ in 0..steps {
            let at = (&three(v, p.phase_voltage()), &three(i, p.base_current()));
            assert_eq!(relay.step(&p, at, Seconds::new(DT)), None, "{v:?}, {i:?}");
        }
    };
    hold(Complex::real(1.0), Complex::new(0.8, -0.6), 240);
    hold(Complex::new(0.02, 0.0), Complex::new(0.0, -4.0), 60);
    hold(Complex::real(1.0), Complex::new(0.8, -0.6), 240);
    hold(Complex::real(1.0), Complex::ZERO, 240);
    hold(Complex::real(1.0), Complex::real(0.1), 240);
}

/// Turned as a motor on a tenth of its rating it trips after 5 s, to the step; on a fiftieth, or for four seconds at a time, it does not.
#[test]
fn a_set_turned_as_a_motor_trips_in_its_time() {
    let p = ac08();
    let three = |x: f64, base: f64| core::array::from_fn(|k| phase(k).scale(x * base));
    let run = |power: f64, on: u32, off: u32| {
        let mut relay = Protection::new(Settings::DIESEL);
        for k in 0..240 * 20 {
            let given = if k % (on + off) < on { -power } else { 0.5 };
            let at = (&three(1.0, p.phase_voltage()), &three(given, p.base_current()));
            if relay.step(&p, at, Seconds::new(DT)).is_some() {
                assert_eq!(relay.tripped(), Some(Trip::ReversePower));
                return Some(f64::from(k + 1) * DT);
            }
        }
        None
    };
    let t = run(0.10, 9_999, 0).unwrap();
    assert!((t - 5.0).abs() < 1.5 * DT, "{t} s");
    assert!(run(0.02, 9_999, 0).is_none() && run(0.10, 960, 240).is_none());
}

/// Taking 0.6 per unit of magnetising current off a bus at 0.9 of its voltage with some power still going out, the impedance it shows is
/// `0.9 / (0.3 + 0.6j)` = 0.6 − 1.2j: outside the circle, which lies between −0.125 and −1.325 about −0.725. Taking 1.2, it is
/// 0.18 − 0.71j, inside, and trips in half a second. Giving 0.6 it does not.
#[test]
fn a_set_without_its_field_trips() {
    let p = ac08();
    let run = |taken: f64| {
        let mut relay = Protection::new(Settings::DIESEL);
        let three = |x: Complex, base: f64| core::array::from_fn(|k| (x * phase(k)).scale(base));
        let (v, i) = (three(Complex::real(0.9), p.phase_voltage()), three(Complex::new(0.3, taken), p.base_current()));
        (1..=480).find(|_| relay.step(&p, (&v, &i), Seconds::new(DT)).is_some()).map(|k| (k, relay.tripped()))
    };
    assert_eq!(run(0.6), None);
    let Some((after, Some(Trip::LossOfField))) = run(1.2) else { panic!("{:?}", run(1.2)) };
    assert!((120..=121).contains(&after), "{after} steps");
    assert_eq!(run(-0.6), None);
}
