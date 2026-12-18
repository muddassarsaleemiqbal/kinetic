//! The built shape's tests: §7.1's AERO-02.

use kn_math::DVec3;
use kn_units::{KilogramsPerCubicMeter, Meters, PascalSeconds};

use crate::panel::{Cylinder, Flow, Prism, Shape};

/// Sea-level air: ρ = 1.225 kg/m³, μ = 1.789e-5 Pa·s (ISO 2533).
fn air(velocity: DVec3) -> Flow {
    Flow {
        air: velocity,
        spin: DVec3::ZERO,
        density: KilogramsPerCubicMeter::new(1.225),
        viscosity: PascalSeconds::new(1.789e-5),
    }
}

/// A force's coefficient on `area` at `speed` in sea-level air.
fn coefficient(force: f64, speed: f64, area: f64) -> f64 {
    force / (0.5 * 1.225 * speed * speed * area)
}

/// AERO-02, the cube: a sharp-edged 1 m cube head-on at 20 m/s has `C_D = 1.05 ± 0.08` (Hoerner ch. 3). By hand:
/// front 0.80, base 0.25, friction on four sides `4 × 0.00297` (Re 1.37·10⁶): 1.062. Turned 90° about any axis it is
/// the same, and its force has no side part.
#[test]
fn aero_02_the_cube() {
    let cube = Shape::cuboid(DVec3::ONE, Meters::new(0.0));
    let w = cube.loads(&air(DVec3::new(20.0, 0.0, 0.0)), None);
    let cd = coefficient(w.force.x, 20.0, 1.0);
    assert!((cd - 1.05).abs() <= 0.08, "cube C_D {cd}");
    assert!((cd - 1.062).abs() < 0.005, "cube C_D {cd} against 1.062 by hand");
    assert!(w.force.y.abs() < 1e-9 && w.force.z.abs() < 1e-9, "{w:?}");
    let side = cube.loads(&air(DVec3::new(0.0, 0.0, 20.0)), None);
    assert!((side.force.z - w.force.x).abs() < 1e-9, "turned: {side:?}");
}

/// AERO-02, the cylinder's drag crisis: a smooth 0.2 m × 4 m cylinder across the flow has `C_D = 1.17` at
/// `Re_D = 10⁵` and 0.35 at `5·10⁵` (Hoerner ch. 3), within 8 %, and along its axis only skin friction.
#[test]
fn aero_02_the_cylinders_drag_crisis() {
    let rod = Cylinder { centre: DVec3::ZERO, axis: DVec3::Y, length: Meters::new(4.0), diameter: Meters::new(0.2) };
    let shape = Shape { panels: Vec::new(), cylinders: vec![rod], prisms: Vec::new() };
    for (re, expected) in [(1.0e5, 1.17), (5.0e5, 0.35)] {
        let speed = re * 1.789e-5 / (1.225 * 0.2);
        let w = shape.loads(&air(DVec3::new(speed, 0.0, 0.0)), None);
        let cd = coefficient(w.force.x, speed, 0.8);
        assert!((cd / expected - 1.0).abs() <= 0.08, "Re {re}: C_D {cd} against {expected}");
    }
    let along = shape.loads(&air(DVec3::new(0.0, 30.0, 0.0)), None);
    assert!(along.force.y > 0.0 && along.force.y < 0.01 * 0.5 * 1.225 * 900.0 * 0.8, "{along:?}");
}

/// AERO-02, the box truck (2.5 m wide, 3.2 m tall, 8 m long, its edges rounded to 0.15 m) at 25 m/s:
/// - head-on `C_D` in the bluff box truck's 0.65–0.85 (Hoerner ch. 3; Ahmed et al., SAE 840300, 1984); by hand
///   front `0.80 − 0.5 × 0.15/√8 ÷ 0.10 = 0.535`, base 0.204 (`L/D = 2.83`), friction `0.002734 × 91.2/8 = 0.031`:
///   0.770;
/// - broadside (90° crosswind), the side force's coefficient on the 25.6 m² side is a bluff block's, between a
///   cube's 1.05 and a broadside plate's 1.17 less the rounding, 0.9 to 1.2 (by hand 0.652 + 0.311 + 0.007 =
///   0.970), with no drag part.
#[test]
fn aero_02_the_box_truck_head_on_and_in_a_crosswind() {
    let truck = Shape::cuboid(DVec3::new(8.0, 3.2, 2.5), Meters::new(0.15));
    let head = truck.loads(&air(DVec3::new(25.0, 0.0, 0.0)), None);
    let cd = coefficient(head.force.x, 25.0, 3.2 * 2.5);
    assert!((0.65..=0.85).contains(&cd), "head-on C_D {cd}");
    assert!((cd - 0.770).abs() < 0.002, "head-on C_D {cd} against 0.770 by hand");
    let side = truck.loads(&air(DVec3::new(0.0, 0.0, 25.0)), None);
    let cy = coefficient(side.force.z, 25.0, 8.0 * 3.2);
    assert!((0.9..=1.2).contains(&cy), "side C_Dy {cy}");
    assert!((cy - 0.970).abs() < 0.002, "side C_Dy {cy} against 0.970 by hand");
    assert!(side.force.x.abs() < 1e-9 && side.force.y.abs() < 1e-9, "{side:?}");
}

/// A 0.1 m square bar 2 m long along z, its faces along x and y, in a 20 m/s wind.
fn bar() -> Shape {
    let prism =
        Prism { centre: DVec3::ZERO, axis: DVec3::Z, face: DVec3::X, length: Meters::new(2.0), side: Meters::new(0.1) };
    Shape { panels: Vec::new(), cylinders: Vec::new(), prisms: vec![prism] }
}

/// The square bar (AERO-14's section): face-on its drag on the side is 2.0 with no cross force, and the same turned
/// 90°; with the flow on a corner (45°) its force is along the flow alone. Moving across a 20 m/s wind at
/// `ẏ/U = 0.05`, its cross force on the wind's dynamic pressure is Parkinson & Smith's
/// `2.69 × 0.05 − 168 × 0.05³ + 6270 × 0.05⁵ − 59 900 × 0.05⁷ = 0.115413` by hand, along its motion (to 1e-9).
#[test]
fn the_square_bar_drags_2_face_on_and_its_cross_force_is_parkinsons() {
    let (bar, area) = (bar(), 0.1 * 2.0);
    let head = bar.loads(&air(DVec3::new(20.0, 0.0, 0.0)), None);
    assert!((coefficient(head.force.x, 20.0, area) - 2.0).abs() < 1e-12 && head.force.y.abs() < 1e-12, "{head:?}");
    let turned = bar.loads(&air(DVec3::new(0.0, 20.0, 0.0)), None);
    assert!((turned.force.y - head.force.x).abs() < 1e-9 && turned.force.x.abs() < 1e-9, "{turned:?}");
    let corner = bar.loads(&air(DVec3::new(20.0, 20.0, 0.0)), None);
    assert!((corner.force.x - corner.force.y).abs() < 1e-9, "{corner:?}");
    let moving = bar.loads(&air(DVec3::new(20.0, -20.0 * 0.05, 0.0)), None);
    let cross = coefficient(moving.force.y, 20.0, area);
    assert!((cross - 0.115_413).abs() < 1e-6, "C_Fy {cross}");
    let slope = (Prism::coefficients(kn_units::Radians::new(1e-6)).lift
        - Prism::coefficients(kn_units::Radians::new(-1e-6)).lift)
        / 2e-6;
    assert!((slope + 2.69 + 2.0).abs() < 1e-6, "dC_L/dα {slope}");
}
