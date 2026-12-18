//! The hydrolock's tests: §9.1's HYDW-10, a pickup's stock intake against a snorkel in a 1.2 m river.

use core::f64::consts::PI;

use kn_math::{DQuat, DVec3};
use kn_units::{
    CubicMeters, KilogramsPerCubicMeter, Meters, MetersPerSecondSquared, MetersToFourth, NewtonMeters, Pascals,
    Radians, Seconds,
};

use super::{Cylinder, Induction, Intake, buckling};

const G: f64 = 9.81;
const RHO: f64 = 1000.0;
const AT_REST: (DVec3, DQuat) = (DVec3::ZERO, DQuat::IDENTITY);

fn water() -> (KilogramsPerCubicMeter, MetersPerSecondSquared) {
    (KilogramsPerCubicMeter::new(RHO), MetersPerSecondSquared::new(G))
}

/// A 100 mm mouth at `height`.
fn mouth(height: f64) -> Intake {
    Intake::round(DVec3::new(0.0, height, 0.0), Meters::new(0.1))
}

/// A 2.8 L four-cylinder diesel's cylinder: 94 mm bore, 100 mm stroke, 160 mm rod, 16.5 to 1.
fn diesel() -> Cylinder {
    Cylinder { bore: Meters::new(0.094), stroke: Meters::new(0.1), rod: Meters::new(0.16), compression: 16.5 }
}

/// A mouth under water takes `C_d A √(2 g (h + Δp/(ρ g)))`: 0.3 m of water over its centre and 5 kPa of vacuum give
/// a head of 0.809684 m and 19.41 L/s; a mouth half under is a weir of 70 mm over its lowest point, 2.663 L/s; one
/// above the water takes none, whatever the vacuum.
#[test]
fn a_mouth_takes_the_orifice_law_under_water_and_the_weir_law_half_under() {
    let vacuum = Pascals::new(5000.0);
    let area = core::f64::consts::FRAC_PI_4 * 0.01;
    let head = 0.3 + 5000.0 / (RHO * G);
    let under = 0.62 * area * kn_math::det::sqrt(2.0 * G * head);
    let got = mouth(0.9).inflow(AT_REST, Meters::new(1.2), vacuum, water()).value();
    assert!((got - under).abs() < 1e-15, "{got} against {under}");
    assert!((got - 0.019_41).abs() < 1e-5, "{got}");

    let weir = 2.0 / 3.0 * 0.62 * (area / 0.1) * kn_math::det::sqrt(2.0 * G) * kn_math::det::pow(0.07, 1.5);
    let got = mouth(0.9).inflow(AT_REST, Meters::new(0.92), vacuum, water()).value();
    assert!((got - weir).abs() < 1e-15, "{got} against {weir}");
    assert!((got - 0.002_663).abs() < 1e-6, "{got}");

    assert!(mouth(0.9).inflow(AT_REST, Meters::new(0.84), vacuum, water()).value().abs() < f64::MIN_POSITIVE);
    assert!((mouth(0.9).breathing(AT_REST, Meters::new(0.9)) - 0.5).abs() < 1e-12);
    assert!(mouth(0.9).breathing(AT_REST, Meters::new(1.2)).abs() < f64::MIN_POSITIVE);
    assert!((mouth(0.9).breathing(AT_REST, Meters::new(0.5)) - 1.0).abs() < f64::MIN_POSITIVE);
}

/// Runs the engine at 1800 rpm (60 intake strokes a second over four cylinders, one every 4 steps at 240 Hz) with
/// its mouth at `height` in a river whose surface is at 1.2 m, and gives the time and water of the first stroke that
/// locks, if any comes within `seconds`.
fn ford(height: f64, seconds: f64) -> Option<(f64, f64)> {
    let (intake, cylinder) = (mouth(height), diesel());
    let mut induction = Induction::new(CubicMeters::new(0.002));
    let dt = 1.0 / 240.0;
    let mut step = 0_u32;
    while f64::from(step) * dt < seconds {
        let q = intake.inflow(AT_REST, Meters::new(1.2), Pascals::new(5000.0), water());
        induction.fill(q, Seconds::new(dt));
        step += 1;
        if step.is_multiple_of(4) {
            let drawn = induction.draw();
            if cylinder.locks(drawn) {
                return Some((f64::from(step) * dt, drawn.value()));
            }
        }
    }
    None
}

/// HYDW-10: the stock intake at 0.9 m fills its 2 L airbox in `2 L / Q` = 0.103048 s, and the next intake stroke,
/// at 7/60 s, draws `Q (7/60 − 0.103048)` = 264.3 mL against a clearance volume of 44.77 mL and locks: within the
/// 1 s the case asks. The snorkel at 2.1 m takes no water in a minute.
#[test]
fn the_stock_intake_locks_within_a_second_and_the_snorkel_never_does() {
    let q = mouth(0.9).inflow(AT_REST, Meters::new(1.2), Pascals::new(5000.0), water()).value();
    let filled = 0.002 / q;
    assert!((filled - 0.103_048).abs() < 1e-6, "{filled}");
    let Some((at, drawn)) = ford(0.9, 1.0) else { panic!("the stock intake did not lock") };
    assert!((at - 7.0 / 60.0).abs() < 1e-12, "{at}");
    let expected = q * (7.0 / 60.0 - filled);
    assert!((drawn - expected).abs() < 1e-12 * expected.max(1.0), "{drawn} against {expected}");
    assert!((diesel().clearance().value() - 4.477_276e-5).abs() < 1e-10);
    assert!(drawn > 5.0 * diesel().clearance().value());
    assert!(at < 1.0);

    assert_eq!(ford(2.1, 60.0), None);
}

/// Water past the clearance volume stops the piston where the cylinder's volume equals it: 100 mL in the diesel's
/// cylinder stops it 0.501022 rad (28.706°) before top dead centre, by the law of cosines, and its volume there is
/// the water's to 1e-15 m³. Water within the clearance volume stops nothing; water filling the cylinder stops it at
/// bottom dead centre.
#[test]
fn the_piston_meets_the_water_where_the_cylinder_holds_it() {
    let cylinder = diesel();
    let Some(angle) = cylinder.stop(CubicMeters::new(1e-4)) else { panic!("100 mL did not lock") };
    assert!((angle.value() - 0.501_021_699).abs() < 1e-9, "{}", angle.value());
    assert!((cylinder.volume(angle).value() - 1e-4).abs() < 1e-15);
    assert_eq!(cylinder.stop(CubicMeters::new(4e-5)), None);
    assert_eq!(cylinder.stop(CubicMeters::new(1e-3)), Some(Radians::new(PI)));
}

/// The rod's force: 300 N·m held at 20° after top dead centre is `T / (ds/dθ) / cos φ` = 13 621.0 N, and the
/// piston's share of it matches the cylinder's own volume slope (virtual work) to 1e-6. Euler's load for a steel rod
/// (210 GPa, I = 2·10⁻⁸ m⁴, 160 mm) is `π² E I / L²` = 1.619 MN.
#[test]
fn the_rod_carries_the_torque_over_the_cranks_lever_and_buckles_at_eulers_load() {
    let cylinder = diesel();
    let theta = 20.0_f64.to_radians();
    let force = cylinder.rod_force(NewtonMeters::new(300.0), Radians::new(theta)).value();
    assert!((force - 13_620.992_237).abs() < 1e-5, "{force}");

    let h = 1e-6;
    let slope = (cylinder.volume(Radians::new(theta + h)).value() - cylinder.volume(Radians::new(theta - h)).value())
        / (2.0 * h);
    let area = core::f64::consts::FRAC_PI_4 * 0.094 * 0.094;
    let piston = 300.0 / (slope / area);
    let (r, l) = (0.05, 0.16);
    let sin_phi = r * kn_math::det::sin(theta) / l;
    let along = kn_math::det::sqrt(1.0 - sin_phi * sin_phi);
    assert!((piston / along - force).abs() < 1e-6 * force, "{piston}");
    assert!(cylinder.rod_force(NewtonMeters::new(300.0), Radians::new(0.0)).value().abs() < f64::MIN_POSITIVE);

    let euler = buckling(Pascals::new(210e9), MetersToFourth::new(2e-8), Meters::new(0.16)).value();
    let hand = PI * PI * 210e9 * 2e-8 / (0.16 * 0.16);
    assert!((euler - hand).abs() < 1e-6, "{euler}");
    assert!((euler - 1_619_231.972).abs() < 1e-3, "{euler}");
}
