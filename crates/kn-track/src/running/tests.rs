//! TR-04 (`tracks.md` §8): the pitch radius, the static tension against the grease fill, the top run's sag and the
//! idler's load in reverse, each against its closed form; and the internal resistance's terms by hand.

use core::f64::consts::PI;

use kn_units::{
    CubicMeters, Meters, MetersPerSecond, Newtons, NewtonsPerMeter, Radians, RadiansPerSecond, SquareMeters,
};

use super::*;

/// A 20 t excavator's side: 49 links of 0.19 m, a 0.38 m sprocket and a 0.36 m idler, three top spans, a 100 mm bore
/// and a 120 kN recoil spring.
fn side() -> Undercarriage {
    Undercarriage {
        chain: Meters::new(49.0 * 0.19),
        sprocket: Meters::new(0.38),
        idler: Meters::new(0.36),
        centres: Meters::new(3.45),
        weight: NewtonsPerMeter::new(2450.0),
        spans: vec![Meters::new(1.2), Meters::new(1.1), Meters::new(1.2)],
        cylinder: SquareMeters::new(PI * 0.05 * 0.05),
        recoil: Recoil {
            preload: Newtons::new(120_000.0),
            stiffness: NewtonsPerMeter::new(4.0e6),
            stroke: Meters::new(0.12),
        },
    }
}

fn close(a: f64, b: f64, rel: f64) -> bool {
    (a - b).abs() <= rel * b.abs().max(1e-12)
}

#[test]
fn the_sprocket_and_the_belt_follow_their_closed_forms() {
    // ISO 606 by hand: 0.19 / (2 sin(π / 21)).
    let r = pitch_radius(Meters::new(0.19), 21).unwrap().value();
    assert!(close(r, 0.637_403_083_281_797_8, 1e-12), "{r}");
    assert!(pitch_radius(Meters::new(0.19), 2).is_none());
    // A chain worn 3 % rides out by the same fraction.
    let worn = pitch_radius(worn_pitch(Meters::new(0.19), 0.03), 21).unwrap().value();
    assert!(close(worn, 1.03 * r, 1e-12));
    // Chordal action: ω r at the chord's middle, ω r cos(π/z) as a bushing seats.
    let spin = RadiansPerSecond::new(2.0);
    let top = chordal_speed(spin, Meters::new(r), Radians::new(PI / 21.0), 21).value();
    let low = chordal_speed(spin, Meters::new(r), Radians::new(0.0), 21).value();
    assert!(close(top, 2.0 * r, 1e-12) && close(low, 2.0 * r * libm::cos(PI / 21.0), 1e-12));
    // Equal wheels: 2C + 2πr exactly; unequal: the exact form by hand, and the design's expansion to O(d⁴/C³).
    let even = open_belt_length(Meters::new(0.4), Meters::new(0.4), Meters::new(3.0)).unwrap().value();
    assert!(close(even, 6.0 + 0.8 * PI, 1e-14));
    let exact = open_belt_length(Meters::new(0.38), Meters::new(0.36), Meters::new(3.45)).unwrap().value();
    assert!(close(exact, 9.224_894_506_010_136, 1e-14), "{exact}");
    let expanded = 6.9 + PI * 0.74 + 0.02 * 0.02 / 3.45;
    assert!((exact - expanded).abs() < 1e-8);
    assert!(open_belt_length(Meters::new(0.4), Meters::new(0.4), Meters::new(0.7)).is_none());
}

#[test]
fn the_idler_settles_where_the_catenary_meets_the_spring() {
    let side = side();
    // Empty cylinder, under the preload: the spring stays put and the tension is the catenary's, by hand.
    let empty = side.settle(CubicMeters::new(0.0)).unwrap();
    assert_eq!(empty.recoil.value(), 0.0);
    assert!(close(empty.slack.value(), 0.085_105_493_989_864_56, 1e-12), "{}", empty.slack.value());
    assert!(close(empty.tension.value(), 3_750.709_071_044_506, 1e-9), "{}", empty.tension.value());
    // Each span's sag w l² / (8 T), and the parabolic cables' extra lengths 8 δ² / (3 l) add back to the slack.
    let extra: f64 = side
        .spans
        .iter()
        .map(|&l| {
            let d = sag(side.weight, l, empty.tension).value();
            8.0 * d * d / (3.0 * l.value())
        })
        .sum();
    assert!(close(extra, empty.slack.value(), 1e-12), "{extra}");
    // Pumping grease takes up slack and raises the tension monotonically, to about 12 kN and 38 mm of sag at 0.3 l (the service range is 12–25 kN).
    let mut last = empty.tension.value();
    for litres in [0.1, 0.2, 0.3] {
        let s = side.settle(CubicMeters::new(litres * 1e-3)).unwrap();
        assert!(s.tension.value() > last);
        last = s.tension.value();
        println!(
            "{litres} l: x_g {:.4} m, T {:.0} N, sag {:.1} mm",
            s.grease.value(),
            last,
            1e3 * sag(side.weight, Meters::new(1.2), s.tension).value()
        );
    }
    // A weak spring: the bisection's root balances 2T = F₀ + k x to 1e-6.
    let mut soft = side.clone();
    soft.recoil =
        Recoil { preload: Newtons::new(10_000.0), stiffness: NewtonsPerMeter::new(2.0e5), stroke: Meters::new(0.12) };
    let s = soft.settle(CubicMeters::new(0.3e-3)).unwrap();
    assert!(s.recoil.value() > 0.0 && s.recoil.value() < 0.12);
    let spring = 10_000.0 + 2.0e5 * s.recoil.value();
    assert!(close(2.0 * s.tension.value(), spring, 1e-6), "2T {} spring {spring}", 2.0 * s.tension.value());
    // Overfilled past the solid spring, the chain cannot be fitted.
    assert!(side.settle(CubicMeters::new(0.03)).is_none());
}

#[test]
fn reverse_drive_loads_the_idler_by_the_thrust() {
    let t = Newtons::new(15_000.0);
    let forward = spans(t, Newtons::new(60_000.0));
    assert_eq!((forward.top.value(), forward.ground.value(), forward.idler.value()), (15_000.0, 75_000.0, 30_000.0));
    let back = spans(t, Newtons::new(-60_000.0));
    assert_eq!((back.top.value(), back.ground.value(), back.idler.value()), (75_000.0, 15_000.0, 90_000.0));
    // The idler's jump is the thrust, and it compresses the spring past its 120 kN preload only beyond 90 kN.
    assert_eq!(side().recoil_under(back.idler).value(), 0.0);
    let hard = spans(t, Newtons::new(-130_000.0));
    assert!(close(side().recoil_under(hard.idler).value(), 40_000.0 / 4.0e6, 1e-12));
}

#[test]
fn internal_resistance_by_hand() {
    // Bekker: 20 t at 10 km/h, 20 (222 + 30) = 5040 N.
    let w = Newtons::new(20_000.0 * 9.806_65);
    assert!(close(bekker_internal(w, MetersPerSecond::new(10.0 / 3.6)).value(), 5040.0, 1e-12));
    // Pins: 2π · 0.15 · 20 kN · 0.06 m / (21 · 0.19 m) a wheel.
    let pins = pin_articulation(Newtons::new(20_000.0), Meters::new(0.06), Meters::new(0.19), 21, 0.15).value();
    assert!(close(pins, 283.451_968_744_943_7, 1e-12), "{pins}");
    // A roller: 0.35 · 40 kN · 0.08 / 0.22.
    let roller = roller_bearing(Newtons::new(40_000.0), Meters::new(0.08), Meters::new(0.22), 0.35).value();
    assert!(close(roller, 0.35 * 40_000.0 * 0.08 / 0.22, 1e-15));
}
