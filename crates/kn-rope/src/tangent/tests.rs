//! Tangents against hand calculations.

use kn_math::DVec3;

use super::{Circle, common};

fn circle(x: f64, y: f64, r: f64, sense: f64) -> Circle {
    Circle { centre: DVec3::new(x, y, 0.0), axis: DVec3::Z, radius: r, sense }
}

/// From a point at distance D the tangent's length is √(D² − r²), and the rope's travel at the tangent point
/// heads for the point.
#[test]
fn a_point_to_circle_tangent_has_its_textbook_length() {
    let c = circle(0.0, 0.0, 0.5, -1.0);
    let p = DVec3::new(3.0, 0.0, 0.0);
    let t = c.tangent(p, true);
    assert!(((t - p).length() - (9.0_f64 - 0.25).sqrt()).abs() < 1e-12);
    assert!((t.length() - 0.5).abs() < 1e-12);
    let travel = c.travel(c.radial(t));
    assert!((travel.dot((p - t).normalize()) - 1.0).abs() < 1e-12);
    // Clockwise about +z (sense −1) and leaving towards +x: over the top.
    assert!(t.y > 0.0);
}

/// A rope over the tops of two circles (the same sense) runs along their outer tangent, √(D² − (r₁ − r₂)²) long;
/// crossing between them (opposite senses), along an inner one, √(D² − (r₁ + r₂)²).
#[test]
fn two_circles_share_their_outer_and_inner_tangents() {
    let a = circle(0.0, 0.0, 0.35, -1.0);
    let b = circle(10.0, 4.0, 0.5, -1.0);
    let d2 = 100.0 + 16.0;
    let (ta, tb) = common(&a, &b);
    assert!(((tb - ta).length() - (d2 - 0.15_f64 * 0.15).sqrt()).abs() < 1e-10);
    let u = (tb - ta).normalize();
    assert!(a.travel(a.radial(ta)).dot(u) > 1.0 - 1e-12);
    assert!(b.travel(b.radial(tb)).dot(u) > 1.0 - 1e-12);
    let b = circle(10.0, 4.0, 0.5, 1.0);
    let (ta, tb) = common(&a, &b);
    assert!(((tb - ta).length() - (d2 - 0.85_f64 * 0.85).sqrt()).abs() < 1e-10);
}

/// A rope arriving horizontally over the top of a sheave and leaving straight down its front wraps a quarter turn.
#[test]
fn a_rope_turning_down_over_a_sheave_wraps_a_quarter_turn() {
    let c = circle(0.0, 0.0, 0.5, -1.0);
    let arrive = c.tangent(DVec3::new(-20.0, 0.5, 0.0), false);
    let leave = c.tangent(DVec3::new(0.5, -20.0, 0.0), true);
    assert!((arrive - DVec3::new(0.0, 0.5, 0.0)).length() < 1e-12);
    assert!((leave - DVec3::new(0.5, 0.0, 0.0)).length() < 1e-12);
    let wrap = c.wrap(c.radial(arrive), c.radial(leave));
    assert!((wrap - core::f64::consts::FRAC_PI_2).abs() < 1e-12);
}
