//! HYDW-06 (`docs/design/air-water-hydro.md` §9.1): Wagner's slamming pressure against deadrise, and a wedge's bottom
//! slamming once as it enters the water.

use kn_math::{DQuat, DVec3};
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, Radians};

use super::{Slamming, mean_pressure, slam_pressure, wagner_factor};
use crate::HydroMesh;

const SEA: KilogramsPerCubicMeter = KilogramsPerCubicMeter::new(1025.0);

/// Wagner's pressure by hand: `½ ρ π² / (4 tan² β) v²`.
fn wagner(degrees: f64, v: f64) -> f64 {
    let tan = degrees.to_radians().tan();
    0.5 * 1025.0 * core::f64::consts::PI.powi(2) / (4.0 * tan * tan) * v * v
}

#[test]
fn hydw_06_a_10_degree_bottom_slams_about_seven_times_harder_than_a_25_degree_one() {
    let p = |degrees: f64| slam_pressure(SEA, Radians::from_degrees(degrees), MetersPerSecond::new(4.0)).value();
    // By hand: 10°, 650.8 kPa; 25°, 93.05 kPa; 6.99 times.
    assert!(((p(10.0) - wagner(10.0, 4.0)) / wagner(10.0, 4.0)).abs() < 1e-12, "{}", p(10.0));
    // Over the wetted width it is `2 tan β` of that: 229.5 kPa at 10°.
    let mean = mean_pressure(SEA, Radians::from_degrees(10.0), MetersPerSecond::new(4.0)).value();
    assert!(
        (mean / (2.0 * 10.0_f64.to_radians().tan() * p(10.0)) - 1.0).abs() < 1e-12
            && (mean / 229.5e3 - 1.0).abs() < 1e-3
    );
    assert!(((p(25.0) - wagner(25.0, 4.0)) / wagner(25.0, 4.0)).abs() < 1e-12);
    let ratio = p(10.0) / p(25.0);
    assert!((6.9..7.1).contains(&ratio), "{ratio}");
    // A flat bottom is held at the 4° floor; a panel moving up does not slam.
    assert!((wagner_factor(Radians::new(0.0)) - wagner_factor(Radians::from_degrees(4.0))).abs() < 1e-9);
    assert!(slam_pressure(SEA, Radians::from_degrees(10.0), MetersPerSecond::new(-1.0)).value().abs() < 1e-12);
}

/// A 2 m wedge of `deadrise`, 2 m wide at its chines, keel at its origin.
fn wedge(deadrise: f64) -> HydroMesh {
    let rise = deadrise.to_radians().tan();
    let mut vertices = Vec::new();
    for x in [-1.0, 1.0] {
        vertices.extend([DVec3::new(x, 0.0, 0.0), DVec3::new(x, rise, -1.0), DVec3::new(x, rise, 1.0)]);
    }
    let triangles = vec![[0, 2, 1], [3, 4, 5], [0, 1, 4], [0, 4, 3], [0, 3, 5], [0, 5, 2], [1, 2, 5], [1, 5, 4]];
    HydroMesh::new(vertices, triangles).unwrap_or_else(|_| unreachable!())
}

#[test]
fn hydw_06_a_dropped_wedge_slams_once_on_its_four_bottom_triangles_at_wagners_pressure() {
    let shell = wedge(10.0);
    let surface = |_: DVec3| Meters::new(0.0);
    let falling = (DVec3::new(0.0, -4.0, 0.0), DVec3::ZERO);
    let mut slamming = Slamming::default();
    let step = |slamming: &mut Slamming, height: f64| {
        let pose = (DVec3::Y * height, DQuat::IDENTITY);
        slamming.step(&shell, pose, falling, (SEA, &surface), MetersPerSecond::new(0.1))
    };
    assert!(step(&mut slamming, 0.5).is_empty(), "dry");
    let impacts = step(&mut slamming, -0.05);
    assert_eq!(impacts.len(), 4, "{impacts:?}");
    for impact in &impacts {
        assert!((impact.deadrise.to_degrees() - 10.0).abs() < 1e-9, "{impact:?}");
        assert!(((impact.pressure.value() - wagner(10.0, 4.0)) / wagner(10.0, 4.0)).abs() < 1e-9);
        assert!(impact.normal.y < 0.0);
    }
    assert!(step(&mut slamming, -0.1).is_empty(), "already wet");
}
