//! The S-cam brake against its shoes' moments by hand.

use kn_units::{Meters, Newtons};

use crate::SCam;

/// A road truck's drive brake, 16.5 inches on a 6 inch adjuster, at a type 30 chamber's 10 kN: the shoes share `0.75 × 10
/// kN × 152.4 / 12.7` = 90 kN; each lining is squeezed by `45 kN × 1.5 / 0.78` = 86.5 kN; the drum gets `2 × 0.4 × 86.5 kN ×
/// 0.2096 m` = 14.51 kN·m, inside the 12 to 18 such brakes give.
#[test]
fn an_s_cam_brake_gives_what_its_shoes_moments_do() {
    let brake = SCam::of_drum(Meters::new(16.5 * 0.0254), Meters::new(0.1524));
    let torque = brake.torque(Newtons::new(1e4)).value();
    assert!((torque / 14_510.0 - 1.0).abs() < 1e-3, "{torque} N·m");
    assert!(brake.torque(Newtons::new(-5.0)).value() == 0.0);
}
