//! PER-15's reserve: no drain below critical power, the drain at `M − CP` above it, recovery at rest, and how long
//! a jog and a sprint last.

use kn_units::{Kelvin, Kilograms, MetersPerSecond, Seconds, Watts};

use super::{Capacity, Effects, Reserve, breathing};
use crate::metabolic::{Surface, locomotion, walking};

const CAP: Capacity = Capacity::REFERENCE;
const BODY: Kilograms = Kilograms::new(80.0);

/// Whole seconds a steady metabolic rate takes to empty a full reserve, stepped at 1 Hz as the design steps it.
fn time_to_empty(metabolic: Watts) -> f64 {
    let mut r = Reserve::full(CAP);
    let mut t = 0.0;
    while r.remaining().value() > 0.0 && t < 7_200.0 {
        r.step(CAP, metabolic, false, Seconds::new(1.0));
        t += 1.0;
    }
    t
}

/// PER-15 (a) and (b): the jerrycan on the flat (348.5 W) leaves W′ full; up the muddy slope (1,277.3 W) it drains
/// at 457.3 W within 1 %, emptying in about 140 s, and refills smoothly once the person sits down.
#[test]
fn per_15_reserve_drain_and_recovery() {
    let v = MetersPerSecond::new(1.2);
    let flat = walking(BODY, Kilograms::new(20.0), v, 0.0, Surface::Paved.factor());
    let mut r = Reserve::full(CAP);
    for _ in 0..600 {
        r.step(CAP, flat, false, Seconds::new(1.0));
    }
    assert_eq!(r.remaining(), CAP.reserve);

    let mud = walking(BODY, Kilograms::new(20.0), v, 0.10, Surface::Bog.factor());
    let mut r = Reserve::full(CAP);
    r.step(CAP, mud, false, Seconds::new(10.0));
    let rate = (CAP.reserve - r.remaining()).value() / 10.0;
    eprintln!("muddy slope drains {rate:.2} W");
    assert!((rate - 457.3).abs() <= 0.01 * 457.3, "{rate}");
    let empty = time_to_empty(mud);
    assert!((139.0..=141.0).contains(&empty), "{empty}");

    // Seated at 85 W the reserve refills with τ = 25 + 20 e^(−0.01 · 0.25 · 735) ≈ 28.2 s: monotone, and 95 % back
    // within about three time constants.
    let mut r = Reserve::full(CAP);
    r.step(CAP, mud, false, Seconds::new(200.0));
    assert_eq!(r.remaining().value(), 0.0);
    let tau = Reserve::recovery_time(CAP, Watts::new(85.0), true).value();
    assert!((tau - (25.0 + 20.0 * libm_exp(-0.01 * 0.25 * 735.0))).abs() < 1e-12);
    let mut last = 0.0;
    for _ in 0..90 {
        r.step(CAP, Watts::new(85.0), true, Seconds::new(1.0));
        let now = r.remaining().value();
        assert!(now > last);
        last = now;
    }
    assert!(last > 0.95 * CAP.reserve.value(), "{last}");
    // While working below critical power the published constant holds: 316 to 862 s.
    let working = Reserve::recovery_time(CAP, Watts::new(500.0), false).value();
    assert!((working - (546.0 * libm_exp(-0.01 * 0.25 * 320.0) + 316.0)).abs() < 1e-12);
}

/// The recovery's exact solution: one 10 s step and ten 1 s steps agree to rounding.
#[test]
fn recovery_step_size() {
    let mut a = Reserve::full(CAP);
    a.step(CAP, Watts::new(1_500.0), false, Seconds::new(60.0));
    let mut b = a;
    a.step(CAP, Watts::new(300.0), false, Seconds::new(10.0));
    for _ in 0..10 {
        b.step(CAP, Watts::new(300.0), false, Seconds::new(1.0));
    }
    assert!((a.remaining().value() - b.remaining().value()).abs() < 1e-8);
}

/// PER-15 (c): a jog at 2.4 m/s on the flat lasts at least 10 min (about 13); a sprint at 5.2 m/s empties the
/// reserve in 45–90 s (about 63).
#[test]
fn per_15_jog_and_sprint() {
    let at = |v: f64| locomotion(BODY, Kilograms::new(0.0), MetersPerSecond::new(v), 0.0, 1.0);
    let jog = time_to_empty(at(2.4));
    let sprint = time_to_empty(at(5.2));
    eprintln!("jog lasts {:.1} min, sprint {sprint:.0} s", jog / 60.0);
    assert!(jog >= 600.0, "{jog}");
    assert!((45.0..=90.0).contains(&sprint), "{sprint}");
}

/// The effects start past half the reserve and taper smoothly to a brisk walk and 65 % strength; heat cuts critical
/// power by 15 % at WBGT 32 °C; breathing quickens with effort.
#[test]
fn effects_and_heat() {
    assert_eq!(Effects::of(0.3), Effects::of(0.5));
    assert!((Effects::of(0.5).top_speed.value() - 5.2).abs() < 1e-12);
    let spent = Effects::of(1.0);
    assert!((spent.top_speed.value() - 1.6).abs() < 1e-12 && (spent.strength - 0.65).abs() < 1e-12);
    let mut last = Effects::of(0.5).strength;
    for i in 1..=50 {
        let e = Effects::of(0.5 + 0.01 * f64::from(i));
        assert!(e.strength < last && e.strength >= 0.65);
        last = e.strength;
    }
    let hot = CAP.in_heat(Kelvin::from_celsius(32.0).unwrap_or(Kelvin::ABSOLUTE_ZERO));
    assert!((hot.critical.value() - 697.0).abs() < 1e-9);
    let mild = CAP.in_heat(Kelvin::from_celsius(20.0).unwrap_or(Kelvin::ABSOLUTE_ZERO));
    assert_eq!(mild, CAP);
    assert!(breathing(Watts::new(100.0)).value() < breathing(Watts::new(900.0)).value());
}

fn libm_exp(x: f64) -> f64 {
    kn_math::det::exp(x)
}
