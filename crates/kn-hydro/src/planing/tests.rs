//! HYDW-05 (`docs/design/air-water-hydro.md` §9.1): a 6 m hard-chine hull planing at 16 m/s, against Savitsky's
//! equations solved by hand.

use kn_math::DVec3;
use kn_units::{
    Kilograms, KilogramsPerCubicMeter, Meters, MetersPerSecond, MetersPerSecondSquared, PascalSeconds, Radians,
};

use super::{Bottom, Planing, equilibrium, lift_coefficient, pressure_centre, sheet, spray};
use crate::{HydroMesh, Water};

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

/// The whisker spray at 4° of trim and 20° of deadrise, by hand: `α` = 16.79°, `Θ` = 35.73°, `Δλ` = 0.3905. At 15 m/s
/// under a 2.2 m beam its path is 1.058 m, its `C_F` 0.002 855 by the ITTC line, and its drag 621.9 N.
#[test]
fn the_whisker_spray_drags_by_the_area_it_wets() {
    let hull = Planing { beam: Meters::new(2.2), deadrise: Radians::from_degrees(20.0) };
    let drag = spray(&hull, Radians::from_degrees(4.0), MetersPerSecond::new(15.0), &SEA).value();
    assert!(near(drag, 621.897, 1e-6), "{drag}");
    let flat = Planing { deadrise: Radians::new(0.0), ..hull };
    assert!(spray(&flat, Radians::from_degrees(4.0), MetersPerSecond::new(15.0), &SEA).value() == 0.0);
}

/// A prism's own beam, deadrise and keel come out of its shell, and it stands in the water by them: trimmed 4° with its
/// transom 0.5 m deep, its keel is wet for 7.168 m, its chines dry for 3.645, and `λ` is 2.430.
#[test]
fn a_bottom_is_read_from_its_shell() {
    let (rise, half) = (1.1 * kn_math::det::tan(0.349_065_85), 1.1);
    let section = [(-0.6, 0.0), (-0.6 + rise, half), (0.6, half), (0.6, -half), (-0.6 + rise, -half)];
    let at = |x: f64| section.map(|(y, z)| DVec3::new(x, y, z));
    let mut triangles = Vec::new();
    for k in 0..5 {
        let n = (k + 1) % 5;
        triangles.extend([[k, k + 5, n + 5], [k, n + 5, n]]);
    }
    for k in 1..4 {
        triangles.extend([[0, k, k + 1], [5, k + 6, k + 5]]);
    }
    let shell = HydroMesh::new([at(-3.0), at(5.0)].concat(), triangles).unwrap();
    let bottom = Bottom::of(&shell).unwrap();
    assert!(near(bottom.planing.beam.value(), 2.2, 1e-12) && near(bottom.planing.deadrise.value(), 0.349_065_85, 1e-9));
    assert!((bottom.keel - DVec3::new(-3.0, -0.6, 0.0)).length() < 1e-12 && near(bottom.length.value(), 8.0, 1e-12));
    let stance = bottom.stance(0.5, Radians::from_degrees(4.0).value());
    assert!(near(stance.keel, 7.168, 1e-3) && near(stance.dry, 3.645, 1e-3) && near(stance.wetted, 2.430, 1e-3));
    // Under its waterline there, by sections summed: a triangle to the chines 0.4004 m up, then the whole beam.
    let (volume, centre) = bottom.wedge(0.5, Radians::from_degrees(4.0).value());
    let slope = kn_math::det::tan(Radians::from_degrees(4.0).value());
    let (mut sum, mut first, n) = (0.0, 0.0, 20_000);
    for i in 0..n {
        let x = (f64::from(i) + 0.5) * 0.5 / slope / f64::from(n);
        let h = 0.5 - x * slope;
        let area = if h < rise { h * h / (rise / half) } else { 2.2 * h - half * rise };
        sum += area * 0.5 / slope / f64::from(n);
        first += area * x * 0.5 / slope / f64::from(n);
    }
    assert!(near(volume, sum, 1e-6) && near(centre, first / sum, 1e-6), "{volume} {centre} against {sum}");
}

/// By hand at 15 m/s with 2.2 m of beam, 20° of deadrise and 4° of trim: 0.191 m³/s a side by Wagner's jet, off a wetted edge 3.65 m long at 35.7° to the stream, so it goes out at 8.2 m/s and
/// up at 3.0.
#[test]
fn a_planing_bottom_throws_wagners_jet() {
    let hull = Planing { beam: Meters::new(2.2), deadrise: Radians::from_degrees(20.0) };
    let s = sheet(&hull, Radians::from_degrees(4.0), MetersPerSecond::new(15.0));
    let [ahead, out, up] = s.leaves.map(MetersPerSecond::value);
    assert!((s.rate.value() - 0.1913).abs() < 1e-3 && (s.long.value() - 3.645).abs() < 0.01, "{s:?}");
    assert!((ahead - 2.82).abs() < 0.02 && (out - 8.23).abs() < 0.02 && (up - 3.0).abs() < 0.02, "{s:?}");
}
