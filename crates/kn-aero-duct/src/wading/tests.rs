//! The wading fan's tests, by hand.

use kn_math::DVec3;
use kn_units::{KilogramsPerCubicMeter, Meters, Pascals, RadiansPerSecond, SquareMeters};

use super::{Blades, Dip};
use crate::{Duct, Fan};

/// AERO-09's fan and path (`duct/tests.rs`).
fn path() -> (Duct, Fan) {
    (
        Duct { area: SquareMeters::new(0.35), losses: 16.286_531, ram: 0.6, through: DVec3::X, shutter: 1.0 },
        Fan { diameter: Meters::new(0.55), shutoff: 0.017, free_delivery: 0.06, efficiency: 0.6, windage: 0.002 },
    )
}

/// The path in still fresh water, its fan's lowest point `depth` m under.
fn dip(depth: f64) -> Dip {
    Dip {
        disc: (Meters::new(0.55), Meters::new(depth)),
        density: [1.183_93, 1_000.0].map(KilogramsPerCubicMeter::new),
        past: [DVec3::ZERO; 2],
    }
}

/// A disc is half under at its middle, its wet half's centroid `4 R / 3π` = 116.7 mm down; at a quarter of its height 19.55 % is under
/// (its segment, `(π/3 − √3/4)/π`), 56.4 mm down.
#[test]
fn a_disc_goes_under() {
    for (depth, share, deep) in [(0.275, 0.5, 0.116_714), (0.137_5, 0.195_501, 0.056_381), (3.0, 1.0, 2.725)] {
        let (sunk, middle) = dip(depth).sunk();
        assert!((sunk - share).abs() < 1e-6 && (middle - deep).abs() < 1e-6, "{sunk} and {middle} at {depth}");
    }
    assert!(dip(-0.1).sunk() == (0.0, 0.0));
}

/// AERO-09's fan at 2,200 rpm takes 8.326 N·m in air and, 20 m down, 844.6 times that, the densities' ratio. With its top just
/// at the surface, half its height of water brings 0.201 m³/s through the core of the 1.520 it asks, 13.2 %.
#[test]
fn a_fan_in_water_takes_what_comes_to_it() {
    let (duct, fan) = path();
    let [air, deep, awash] = [-1.0, 20.0, 0.55].map(|d| {
        let point = dip(d).operate(&duct, Some(&fan), RadiansPerSecond::new(230.383_461));
        point.torque.value()
    });
    assert!((air / 8.326 - 1.0).abs() < 1e-3 && (deep / air / 844.645 - 1.0).abs() < 1e-3, "{air} and {deep} N·m");
    assert!((awash / deep / 0.132_479 - 1.0).abs() < 1e-3, "{awash} of {deep} N·m");
}

/// Half under on a warm viscous clutch (0.3 N·m·s, its pulley at 230 rad/s) it settles at 42.58 rad/s, where the clutch gives the
/// 56.2 N·m it takes, the water reaching it 46.7 % of what it asks, within a second; on a cold one (0.02) at 8.18 rad/s; by hand, the balance solved apart.
#[test]
fn a_clutch_lets_a_drowned_fan_slow() {
    let (duct, fan) = path();
    for (grip, settles) in [(0.3, 42.577), (0.02, 8.178)] {
        let mut speed = RadiansPerSecond::new(230.0);
        for _ in 0..240 {
            speed = dip(0.275).spin((&duct, &fan), speed, 0.08, |w| grip * (230.0 - w), 1.0 / 240.0);
        }
        // The fan's torque is eased below a radian a second (`fan`), 1.5 % of it at 8 rad/s.
        assert!((speed.value() / settles - 1.0).abs() < 0.02, "{} against {settles} rad/s", speed.value());
    }
}

/// The warm clutch's fan above feels 2,451 Pa: its nylon blades bend 7.23 mm forward at 29.9 MPa, against 0.54 mm in air at 2,200 rpm.
/// 30 kPa on the outer 100 mm alone, a fan's that meets the water before it slows, bends them 80 mm, into the core of most cars,
/// and breaks them at 304 MPa. By hand, the load summed in 20,000 slices.
#[test]
fn water_bends_the_blades_into_the_core() {
    let (_, fan) = path();
    for (pressure, wet, tip, stress) in [
        (2_450.865, 0.2, 0.007_233_62, 29.913_5),
        (181.92, 0.2, 0.000_536_929, 2.220_38),
        (30_000.0, 0.1, 0.079_847_4, 303.911),
    ] {
        let bent = Blades::NYLON.bend(&fan, Pascals::new(pressure), Meters::new(wet));
        assert!((bent.tip.value() / tip - 1.0).abs() < 1e-4, "{bent:?}");
        assert!((bent.stress.value() / 1e6 / stress - 1.0).abs() < 1e-4, "{bent:?}");
    }
}
