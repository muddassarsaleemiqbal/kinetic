//! Wear takes the area it is given off a wheel's face, by the published regimes, and a hollow tread steers harder.

use kn_align::{Piece, Plan, Pose};
use kn_units::{Meters, Pascals, Radians, RadiansPerMeter, SquareMeters};
use libm::{asin, atan, sqrt};

use super::{Worn, rolled_off};
use crate::section::Section;
use crate::table::{ContactTable, Pair};

fn m(v: f64) -> Meters {
    Meters::new(v)
}

/// Braghin's three regimes, µg/(m mm²) at N/mm², met end to end.
#[test]
fn steel_wears_by_three_regimes() {
    let rate = |i: f64| rolled_off(Pascals::new(i * 1e6)) * 1e3;
    for (i, hand) in [(2.0, 10.6), (10.0, 53.0), (40.0, 55.1), (77.2, 55.1), (87.2, 674.1)] {
        assert!((rate(i) - hand).abs() < 1e-9 * hand, "{} at {i}", rate(i));
    }
    assert!((rate(10.4) - rate(10.399_999)).abs() < 0.1);
}

/// A patch takes its area off, deepest in its middle at a half ellipse's `2 A / (π b)`, and none beyond its edges; the
/// lathe takes the hollow out with a cut as deep.
#[test]
fn a_patch_wears_a_groove() {
    let mut worn = Worn::default();
    for _ in 0..100 {
        worn.rub(m(0.752), m(0.006), SquareMeters::new(1e-8));
    }
    assert!((worn.area().value() - 1e-6).abs() < 1e-15, "{:?}", worn.area());
    let deepest = 2.0 * 1e-6 / (core::f64::consts::PI * 0.006);
    assert!((worn.hollow().value() - deepest).abs() < 0.01 * deepest, "{:?} for {deepest}", worn.hollow());
    let depth = |x: f64| worn.depth(m(x)).value();
    assert!((depth(0.755) - deepest * sqrt(0.75)).abs() < 0.03 * deepest && depth(0.761).abs() < 1e-12);
    let hollow = worn.hollow();
    worn.turn(m(0.0));
    assert_eq!((worn.area().value(), worn.turned(), worn.depth(m(0.752))), (0.0, hollow, hollow));
}

/// A 1:20 tread worn to an arc of 400 mm on a rail head of 300: its rolling radii part `R_w / (R_w − R_r)` as fast with
/// the shift, 4 times the cone's 0.05 (Wickens, *Fundamentals of Rail Vehicle Dynamics*, 2003, §2.3, whose roll of the
/// axle takes the last `(s₀ + R_r λ) / (s₀ − r₀ λ)`).
#[test]
fn a_hollow_tread_steers_harder() {
    let (r0, s0, cone, head, tread) = (0.46, 0.75, 0.05, 0.3, 0.4);
    let slope = atan(cone);
    let plan = |x: f64, z: f64, heading: f64, piece| {
        let pose = Pose { x: m(x), z: m(z), heading: Radians::new(heading) };
        Plan::new(pose, &[piece]).unwrap()
    };
    let wheel = plan(-0.03, r0 + 0.03 * cone, -slope, Piece::Line { length: m(0.06 * sqrt(1.0 + cone * cone)) });
    let half = asin(0.025 / head);
    let arc = Piece::Arc { length: m(2.0 * head * half), curvature: RadiansPerMeter::new(-1.0 / head) };
    let crown = plan(0.0, 0.0, half, arc).sample(m(head * half)).pose;
    let rail = plan(-crown.x.value(), -crown.z.value(), half, arc);
    let pair = Pair {
        wheel: Section::new(&wheel, m(5e-5)).unwrap(),
        rail: Section::new(&rail, m(5e-5)).unwrap(),
        taping: m(s0),
        rail_at: m(s0),
        incline: Radians::new(slope),
    };
    let at = |pair: &Pair| ContactTable::new(pair).unwrap().conicity(m(0.003)).unwrap();
    let new = at(&pair);
    assert!((new - cone).abs() < 0.06 * cone, "{new}");
    // Hollowed 28 mm wide, deepest at the taping line.
    let worn = pair.worn(|x| {
        let u = x.value() - s0;
        m((0.0225 * 0.0225 - u * u).max(0.0) / (2.0 * tread))
    });
    let (now, hand) = (at(&worn), cone * tread / (tread - head) * (s0 + head * cone) / (s0 - r0 * cone));
    eprintln!("conicity {new:.4}, hollow {now:.4} against {hand:.4}");
    assert!((now - hand).abs() < 0.03 * hand, "{now} against {hand}");
}
