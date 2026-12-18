//! HYDW-05 (`docs/design/air-water-hydro.md` §9.1): a 6 m hard-chine hull planing at 16 m/s, against Savitsky's
//! equations solved by hand.

use kn_units::{
    Kilograms, KilogramsPerCubicMeter, Meters, MetersPerSecond, MetersPerSecondSquared, PascalSeconds, Radians,
};

use super::{Planing, equilibrium, lift_coefficient, pressure_centre};
use crate::Water;

const SEA: Water = Water {
    density: KilogramsPerCubicMeter::new(1025.0),
    viscosity: PascalSeconds::new(1.188e-6 * 1025.0),
    gravity: MetersPerSecondSquared::new(9.81),
};

fn near(actual: f64, expected: f64, tolerance: f64) -> bool {
    ((actual - expected) / expected).abs() <= tolerance
}

#[test]
fn hydw_05_a_planing_hull_runs_at_savitskys_trim_wetted_length_and_resistance() {
    // B = 2.1 m, β = 15°, 1400 kg at 16 m/s (C_V = 3.525), its centre of gravity 1.5 m forward of the transom. By
    // hand (C_Lβ = 0.023737 → C_L0 = 0.037287; trim and λ by bisection; V₁, D_f with the ITTC line): τ = 2.7544°,
    // λ = 0.97058, D_f = 1442.3 N, R = Δ tan τ + D_f / cos τ = 2104.7 N.
    let hull = Planing { beam: Meters::new(2.1), deadrise: Radians::from_degrees(15.0) };
    let speed = MetersPerSecond::new(16.0);
    let run =
        equilibrium(&hull, Kilograms::new(1400.0), Meters::new(1.5), speed, &SEA).unwrap_or_else(|| unreachable!());
    let tau = run.trim.to_degrees();
    assert!((2.5..=4.5).contains(&tau), "trim {tau}°");
    assert!(near(tau, 2.754_382_520_456_213, 1e-6), "trim {tau}°");
    assert!(near(run.wetted, 0.970_577_722_612_680_4, 1e-6), "λ {}", run.wetted);
    assert!(near(run.friction.value(), 1_442.315_649_681_241, 1e-6));
    assert!(near(run.resistance.value(), 2_104.728_124_139_881, 1e-6), "R {:?}", run.resistance);
    // The lift carries the weight, through the centre of gravity.
    let cv = 16.0 / (9.81_f64 * 2.1).sqrt();
    let lift = 0.5 * 1025.0 * 16.0 * 16.0 * 2.1 * 2.1 * lift_coefficient(run.trim, run.wetted, cv, hull.deadrise);
    assert!(near(lift, 1400.0 * 9.81, 1e-9));
    assert!(near(pressure_centre(run.wetted, cv) * run.wetted * 2.1, 1.5, 1e-9));
    // A centre of gravity beyond any centre of pressure has no equilibrium.
    assert!(equilibrium(&hull, Kilograms::new(1400.0), Meters::new(20.0), speed, &SEA).is_none());
}
