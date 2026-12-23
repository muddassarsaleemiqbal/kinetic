//! The built shape's tests: §7.1's AERO-02.

use kn_math::{DVec3, det};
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
    let shape = Shape { cylinders: vec![rod], ..Shape::default() };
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
    Shape { prisms: vec![prism], ..Shape::default() }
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

/// Ahmed's body (1.044 × 0.389 × 0.288 m, its slant 222 mm long at `slant`) in air along x.
fn ahmed(slant: f64) -> Shape {
    let (l, w, h, long) = (1.044, 0.389, 0.288, 0.222);
    let (back, down) = (long * det::cos(slant), long * det::sin(slant));
    let panel = |centroid: DVec3, normal: DVec3, half: [DVec3; 2]| crate::Panel {
        centroid,
        normal,
        half,
        edge: Meters::new(0.1),
        porosity: 0.0,
    };
    let z = DVec3::Z * (0.5 * w);
    let (roof, base) = (l - back, h - down);
    Shape {
        panels: vec![
            panel(DVec3::new(0.0, 0.5 * h, 0.0), DVec3::NEG_X, [DVec3::Y * (0.5 * h), z]),
            panel(DVec3::new(0.5 * roof, h, 0.0), DVec3::Y, [DVec3::X * (0.5 * roof), z]),
            panel(DVec3::new(0.5 * l, 0.0, 0.0), DVec3::NEG_Y, [DVec3::X * (0.5 * l), z]),
            panel(
                DVec3::new(roof + 0.5 * back, h - 0.5 * down, 0.0),
                DVec3::new(det::sin(slant), det::cos(slant), 0.0),
                [DVec3::new(0.5 * back, -0.5 * down, 0.0), z],
            ),
            panel(DVec3::new(l, 0.5 * base, 0.0), DVec3::X, [DVec3::Y * (0.5 * base), z]),
        ],
        ..Shape::default()
    }
}

/// AERO-02's tail: Ahmed, Ramm and Faltin's body (SAE 840300, 1984) at 60 m/s. Its slant and base drag 0.140 and 0.070 at 25°, to 0.04 with the skin's
/// own;
/// its highest pressure drag is at 30° and falls away past it, where the flow lets go, and it is least near 12.5°; at 25° the
/// slant lifts it by 0.28 (Strachan and others' measurement).
#[test]
fn aero_02_the_sloping_tail() {
    let front = 0.389 * 0.288;
    let at = |degrees: f64| {
        let shape = ahmed(degrees.to_radians());
        let whole = shape.loads(&air(DVec3::X * 60.0), None);
        let nose = Shape { panels: shape.panels.iter().take(1).copied().collect(), ..Shape::default() };
        // The nose's own is taken out: Ahmed's is round.
        let nose = nose.loads(&air(DVec3::X * 60.0), None);
        (coefficient(whole.force.x - nose.force.x, 60.0, front), coefficient(whole.force.y, 60.0, front))
    };
    let drags = [0.0, 5.0, 12.5, 25.0, 30.0, 35.0, 40.0].map(at);
    println!("{drags:.3?}");
    let [_, _, gentle, steep, most, gone, _] = drags;
    assert!((steep.0 - 0.210).abs() < 0.04, "{steep:?}");
    assert!((steep.1 - 0.28).abs() < 0.04, "{steep:?}");
    assert!(most.0 > 0.28 && gone.0 < 0.225 && gentle.0 < 0.195, "{drags:?}");
}

/// By hand from EN 1991-1-4's figure 7.28: a pole at a Reynolds number of 4e5 and a thousandth rough drags with `1.2 − 0.36 / 0.841` = 0.772, a smooth one with 0.35; both with 1.17 at 1e5. A 5 m plate with a millimetre of grain at 1e7 rubs with `(1.89 + 1.62 · 3.70)^−2.5` = 5.73e-3, twice a
/// smooth one's 2.9e-3, and grain that lies in its sublayer does nothing.
#[test]
fn roughness_drags() {
    let pole = |re: f64, rough: f64| super::Cylinder::rough_drag(re, rough);
    assert!((pole(4e5, 1e-3) - 0.772).abs() < 1e-3 && (pole(4e5, 0.0) - 0.35).abs() < 1e-12, "{}", pole(4e5, 1e-3));
    assert!((pole(1e5, 1e-3) - 1.17).abs() < 1e-9 && pole(1e5, 0.0) == pole(1e5, 1e-3));
    let plate = |rough: f64| super::rough_friction(1e7, rough);
    assert!((plate(2e-4) / 5.733e-3 - 1.0).abs() < 0.01, "{}", plate(2e-4));
    assert!((plate(0.0) / 2.83e-3 - 1.0).abs() < 0.03 && plate(5e-6) == plate(0.0), "{}", plate(0.0));
}
