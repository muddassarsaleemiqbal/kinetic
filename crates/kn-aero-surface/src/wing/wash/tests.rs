//! The wash against the wing's own downwash and the elliptic wing's closed form.

use core::f64::consts::PI;

use kn_math::{DVec3, det};
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond};

use crate::{Section, Strip, Wing};

const SPAN: f64 = 11.0;

/// An elliptic wing of root chord `root` on a straight quarter-chord line, in 40 cosine-spaced strips.
fn elliptic(root: f64) -> Wing {
    let plain = Wing::rectangular(Meters::new(SPAN), Meters::new(root), 40, Section::thin(0.0));
    let strips = plain.strips().iter().map(|s| {
        let y = 2.0 * (s.start.y + (s.end.y - s.start.y) * s.control) / SPAN;
        Strip { chord: Meters::new(root * det::sqrt(1.0 - y * y)), ..*s }
    });
    Wing::new(strips.collect(), DVec3::X)
}

/// Solved at 0.05 rad in 50 m/s, the elliptic wing's downwash is `C_L / (π AR)` at its own line, to 1 %, and twice that
/// far behind it (Prandtl; Munk; the `2 C_L / (π AR)` of `air-water-aero.md` §2.4), to the 4 % the legs' cores take off
/// it, over the middle half of its span; a span ahead of it the air rises, by its bound vortex alone; and level with a wake let down 0.05 rad a tail two
/// chords behind stands in the same wash as one that far over the wing's own plane.
#[test]
fn elliptic_wing_washes_down_twice_as_much_far_behind() {
    let root = 1.5;
    let mut wing = elliptic(root);
    let (sin, cos) = det::sin_cos(0.05);
    let air = vec![DVec3::new(cos, 0.0, sin) * 50.0; 40];
    let rho = 1.225;
    let lift = wing.solve(&air, KilogramsPerCubicMeter::new(rho), MetersPerSecond::new(340.0)).force.length();
    let area = PI / 4.0 * SPAN * root;
    let coefficient = lift / (0.5 * rho * 2500.0 * area);
    let own = coefficient / (PI * SPAN * SPAN / area);
    let down = |x: f64, y: f64, z: f64, wake: DVec3| -wing.wash(DVec3::new(x, y, z), wake).z / 50.0;
    for p in wing.control_points().filter(|p| p.y.abs() < 0.25 * SPAN) {
        let y = p.y;
        let (here, far) = (down(0.0, y, 0.0, DVec3::X), down(50.0 * SPAN, y, 0.0, DVec3::X));
        assert!((here / own - 1.0).abs() < 0.01, "at {y}: {here} against {own}");
        assert!((far / (2.0 * own) - 1.0).abs() < 0.04, "at {y}: {far} against {}", 2.0 * own);
    }
    assert!(down(-SPAN, 0.0, 0.0, DVec3::X) < 0.0);
    let wake = DVec3::new(cos, 0.0, sin);
    let across = DVec3::new(-sin, 0.0, cos);
    let at = wake * (2.0 * root) + across * 0.4;
    let tilted = wing.wash(at, wake).dot(across);
    assert!((tilted + 50.0 * down(2.0 * root, 0.0, 0.4, DVec3::X)).abs() < 1e-3 * tilted.abs(), "{tilted}");
}
