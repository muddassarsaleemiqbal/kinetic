//! A braked crawler on paving: TR-06's standstill where `μ` holds it, and a slide at Coulomb's
//! `a = g (sin θ − μ cos θ)` where it cannot (`tracks.md` §8).

use kn_math::DVec3;
use kn_units::Radians;

use super::crawler::{FRICTION, crawler};
use crate::Plane;

const STEP: f64 = 1.0 / 240.0;

#[expect(clippy::as_conversions, reason = "test arithmetic: a whole count of steps from seconds")]
fn steps(seconds: f64) -> u32 {
    libm::round(seconds / STEP) as u32
}

/// TR-06 on paving: 20° is below `atan μ` (26.6°), so the braked machine holds for 60 s; it may not drift 0.5 mm.
#[test]
fn braked_crawler_holds_on_20_degrees_for_a_minute() {
    let slope = Radians::new(20f64.to_radians());
    let road = Plane::slope(slope);
    let mut c = crawler(slope);
    c.brake(50_000.0);
    for _ in 0..steps(1.0) {
        c.step(&road);
    }
    let up = DVec3::new(libm::cos(slope.value()), libm::sin(slope.value()), 0.0);
    let start = c.at();
    for _ in 0..steps(60.0) {
        c.step(&road);
    }
    let drift = (c.at() - start).dot(up);
    let loads: f64 = c.tracks.iter().flat_map(|t| t.loads()).map(|n| n.value()).sum();
    let g = c.world.settings().gravity.length();
    let weight = super::crawler::MASS * g * libm::cos(slope.value());
    eprintln!("drift {:.4} mm, loads {loads:.1} N against {weight:.1} N", drift * 1e3);
    assert!(drift.abs() < 0.5e-3, "drift {drift}");
    assert!((loads - weight).abs() < 1e-3 * weight, "loads {loads} against {weight}");
}

/// 30° is past `atan μ`: the braked machine slides down at `g (sin θ − μ cos θ)`, within 0.5 %.
#[test]
fn braked_crawler_slides_on_30_degrees_at_coulombs_rate() {
    let slope = Radians::new(30f64.to_radians());
    let road = Plane::slope(slope);
    let mut c = crawler(slope);
    c.brake(50_000.0);
    let down = -DVec3::new(libm::cos(slope.value()), libm::sin(slope.value()), 0.0);
    let speed = |c: &super::crawler::Crawler| c.world.velocity(c.frame).unwrap().0.dot(down);
    for _ in 0..steps(1.0) {
        c.step(&road);
    }
    let v1 = speed(&c);
    for _ in 0..steps(2.0) {
        c.step(&road);
    }
    let v2 = speed(&c);
    let a = (v2 - v1) / 2.0;
    let g = c.world.settings().gravity.length();
    let (s, co) = (libm::sin(slope.value()), libm::cos(slope.value()));
    let hand = g * (s - FRICTION * co);
    eprintln!("slide {a:.5} m/s² against {hand:.5}");
    assert!((a - hand).abs() < 5e-3 * hand, "{a} against {hand}");
}
