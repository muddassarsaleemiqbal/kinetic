//! IMP-01: an 80 × 80 × 2.0 mm mild steel tube, σ₀ 297.5 MPa, 0.40 m long.

use kn_units::{Meters, MetersPerSecond, Pascals};

use super::{RateLaw, Tube};

/// `a` within `tolerance` (a fraction) of `b`.
fn near(a: f64, b: f64, tolerance: f64) -> bool {
    (a / b - 1.0).abs() <= tolerance
}

/// IMP-01, by Abramowicz and Jones's closed forms: H = 23.2 mm, P_m = 53.15 kN, 10.63 kJ over 200 mm; at 10 m/s the
/// folds strain at 108 1/s and Cowper and Symonds (D 40.4, q 5) raise the mean force to 117.85 kN; within 1 %. The
/// stroke stops at 0.73 L.
#[test]
fn imp_01_a_square_tube_folds_at_its_mean_force() {
    let tube = Tube::Box { a: Meters::new(0.08), b: Meters::new(0.08), wall: Meters::new(0.002) };
    let flow = Pascals::new(297.5e6);
    assert!(near(tube.fold().value(), 0.0232, 0.01), "H {}", tube.fold().value());
    assert!(near(tube.mean_force(flow).value(), 53.15e3, 0.01), "P_m {}", tube.mean_force(flow).value());
    let length = Meters::new(0.4);
    assert!(near(tube.work(flow, Meters::new(0.2), length).value(), 10.63e3, 0.01));
    let dynamic = tube.dynamic_force(flow, MetersPerSecond::new(10.0), RateLaw::MILD_STEEL).value();
    assert!(near(dynamic, 117.85e3, 0.01), "P_dyn {dynamic}");
    let solid = tube.work(flow, Meters::new(1.0), length).value();
    assert!(near(solid, tube.mean_force(flow).value() * 0.73 * 0.4, 1e-12), "stroke");
}
