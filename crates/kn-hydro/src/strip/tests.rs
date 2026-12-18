//! Strip theory's tests: Lewis's fit, a half-immersed circle and a box against hand sums.

use core::f64::consts::PI;

use kn_math::{DMat3, DVec3, det};
use kn_units::{CubicMeters, KilogramsPerCubicMeter, Meters};

use super::{Section, added_mass, lewis, sectional, waterline};
use crate::HydroMesh;

const RHO: f64 = 1025.0;

/// A horizontal cylinder along `x`, `length` long, its section a regular `sides`-gon of radius `radius` with a
/// corner at each side of the waterline and one at the keel.
fn cylinder(radius: f64, length: f64, sides: u32) -> HydroMesh {
    let ring = |x: f64| {
        (0..sides).map(move |k| {
            let a = 2.0 * PI * f64::from(k) / f64::from(sides);
            DVec3::new(x, radius * det::sin(a), radius * det::cos(a))
        })
    };
    let mut vertices: Vec<DVec3> = ring(-0.5 * length).chain(ring(0.5 * length)).collect();
    let n = usize::try_from(sides).unwrap_or(0);
    vertices.push(DVec3::new(-0.5 * length, 0.0, 0.0));
    vertices.push(DVec3::new(0.5 * length, 0.0, 0.0));
    let mut triangles = Vec::new();
    for k in 0..n {
        let j = (k + 1) % n;
        triangles.extend([[k, j, n + j], [k, n + j, n + k], [2 * n, j, k], [2 * n + 1, n + k, n + j]]);
    }
    let flipped: Vec<[usize; 3]> = triangles.iter().map(|&[a, b, c]| [a, c, b]).collect();
    HydroMesh::new(vertices.clone(), triangles).or_else(|_| HydroMesh::new(vertices, flipped)).unwrap_or_default()
}

/// Lewis's fit inverts the map's own beam-to-draft ratio and area coefficient: `a₁ = 0.2`, `a₃ = 0.05` give
/// `H = 1.25/0.85` and `σ = (π/4)(1 − 0.04 − 0.0075)/(1.05² − 0.04)`, and back to 1e-12.
#[test]
fn lewis_fit_gives_back_the_maps_coefficients() {
    let (a1, a3) = (0.2, 0.05);
    let ratio = (1.0 + a1 + a3) / (1.0 - a1 + a3);
    let sigma = PI / 4.0 * (1.0 - a1 * a1 - 3.0 * a3 * a3) / ((1.0 + a3) * (1.0 + a3) - a1 * a1);
    let (b1, b3) = lewis(ratio, sigma);
    assert!((b1 - a1).abs() < 1e-12 && (b3 - a3).abs() < 1e-12, "{b1} {b3}");
    assert_eq!(lewis(1.0, PI / 4.0), (0.0, 0.0));
}

/// A half-immersed circle (a 64-gon of radius 1 m): beam 2 m, draft 1 m, area `16 sin(π/32)` m², and the fit gives
/// 1607.487 kg/m both ways, 0.16 % under `½ ρ π R²` = 1610.066, the polygon's corners. Ten stations over 10 m give
/// heave and sway ten times that, pitch and yaw `Σ x²` = 82.5 m² times it, and no coupling about the middle.
#[test]
fn a_half_immersed_cylinder_carries_half_a_circles_water() {
    let shell = cylinder(1.0, 10.0, 64);
    let section = Section::cut(&shell, 0.3, 0.0);
    assert!((section.beam - 2.0).abs() < 1e-12 && (section.draft - 1.0).abs() < 1e-12, "{section:?}");
    assert!((section.area - 16.0 * det::sin(PI / 32.0)).abs() < 1e-12, "{}", section.area);
    let (heave, sway) = sectional(&section, RHO);
    assert!((heave - 1_607.487_317).abs() < 1e-5 && (sway - heave).abs() < 1e-9, "{heave} {sway}");
    assert!((heave / (0.5 * RHO * PI) - 1.0).abs() < 2e-3);

    let added = added_mass(&shell, Meters::new(0.0), 10, KilogramsPerCubicMeter::new(RHO));
    let expect = DMat3::from_diagonal(DVec3::new(0.0, 10.0 * heave, 10.0 * heave));
    assert!(added.mass.abs_diff_eq(expect, 1e-6), "{:?}", added.mass);
    let turning = DMat3::from_diagonal(DVec3::new(0.0, 82.5 * heave, 82.5 * heave));
    assert!(added.inertia.abs_diff_eq(turning, 1e-6), "{:?}", added.inertia);
    assert!(added.coupling.abs_diff_eq(DMat3::ZERO, 1e-6), "{:?}", added.coupling);
}

/// A box 2 m wide floating 1 m deep (`H` = 1, `σ` = 1) has `a₁` = 0 and `a₃` = −0.140362, so `C_v` = `C_h` = 1.4332
/// and 2307.550 kg/m both ways (DNV-RP-C205 tabulates 1.51 for a square in unbounded water; Lewis's form rounds the
/// corners). Set 0 to 10 m along, it couples heave to pitch by `∫ a₃₃ x dx` = 50 a₃₃ and sway to yaw by −50 a₂₂, its
/// pitch is `Σ x²` = 332.5 m² times a₃₃ and what is left of it once the heave is taken out stays positive.
#[test]
fn a_box_off_the_origin_couples_heave_to_pitch_and_sway_to_yaw() {
    let shell = HydroMesh::block(DVec3::new(0.0, -1.0, -1.0), DVec3::new(10.0, 1.0, 1.0));
    let section = Section::cut(&shell, 5.5, 0.0);
    assert!((section.beam - 2.0).abs() < 1e-12 && (section.draft - 1.0).abs() < 1e-12, "{section:?}");
    assert!((section.area - 2.0).abs() < 1e-12);
    let (heave, sway) = sectional(&section, RHO);
    assert!((heave - 2_307.550_270).abs() < 1e-5 && (sway - heave).abs() < 1e-9, "{heave} {sway}");

    let added = added_mass(&shell, Meters::new(0.0), 10, KilogramsPerCubicMeter::new(RHO));
    assert!((added.coupling.z_axis.y - 50.0 * heave).abs() < 1e-6, "{:?}", added.coupling);
    assert!((added.coupling.y_axis.z + 50.0 * sway).abs() < 1e-6, "{:?}", added.coupling);
    assert!((added.inertia.z_axis.z - 332.5 * heave).abs() < 1e-6, "{:?}", added.inertia);
    let left = added.inertia.z_axis.z - added.coupling.z_axis.y * added.coupling.z_axis.y / added.mass.y_axis.y;
    assert!(left > 0.0 && (left - (332.5 - 250.0) * heave).abs() < 1e-6, "{left}");
}

/// Above the water a station has no section and no added mass.
#[test]
fn a_dry_station_carries_nothing() {
    let shell = HydroMesh::block(DVec3::new(0.0, 1.0, -1.0), DVec3::new(10.0, 2.0, 1.0));
    let section = Section::cut(&shell, 5.0, 0.0);
    assert!(section.area.abs() < f64::MIN_POSITIVE, "{section:?}");
    assert_eq!(sectional(&section, RHO), (0.0, 0.0));
}

/// The waterline of a 2 m box displacing 7.5 m³ of its 40 m³ lies `7.5 / 20 − 1` = −0.625 m from its middle.
#[test]
fn the_waterline_floats_the_volume_asked_for() {
    let shell = HydroMesh::block(DVec3::new(0.0, -1.0, -1.0), DVec3::new(10.0, 1.0, 1.0));
    let level = waterline(&shell, CubicMeters::new(7.5)).value();
    assert!((level + 0.625).abs() < 1e-12, "{level}");
}
