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

/// Kecman's most moment for 50 × 50 mm tubes of 451 MPa steel, 1 and 2 mm thick, as the open paper that prints his
/// formulas has them (its table 3): 1,412 N·m with the flange buckled first and 3,112 N·m fully plastic, within 0.5 %. Bent
/// on, his 38.4 × 38.4 × 1.6 mm tube bears half its most after twenty degrees, and less the farther.
#[test]
fn a_box_tube_bends_at_kecmans_moment_and_bears_less_as_it_folds() {
    let (steel, flow) = (Pascals::new(200e9), Pascals::new(451e6));
    let tube = |side: f64, wall: f64| Tube::Box { a: Meters::new(side), b: Meters::new(side), wall: Meters::new(wall) };
    for (wall, most) in [(0.001, 1412.0), (0.002, 3112.0)] {
        let m = tube(0.05, wall).most_moment(flow, steel).value();
        assert!((m / most - 1.0).abs() < 5e-3, "{m} N·m against {most}");
    }
    let his = tube(0.0384, 0.0016);
    let most = his.most_moment(flow, steel).value();
    let at = |deg: f64| his.folded_moment(flow, steel, kn_units::Radians::new(deg.to_radians())).value() / most;
    let falls = [0.0, 10.0, 20.0, 30.0].map(at);
    assert!(falls.is_sorted_by(|a, b| a >= b), "{falls:?}");
    assert!((falls[0] - 1.0).abs() < 1e-12 && (0.4..0.55).contains(&falls[2]), "{falls:?}");
}
