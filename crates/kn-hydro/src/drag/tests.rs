//! A shell's drag against what a flat plate's coefficient and the ITTC line give by hand.

use kn_math::{DQuat, DVec3};
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecondSquared, PascalSeconds};

use super::{ACROSS, PLATE, WHOLE, drag};
use crate::HydroMesh;
use crate::resist::{Water, friction_line};

/// Water with next to no viscosity: only the form drag is left.
const fn water(viscosity: f64) -> Water {
    Water {
        density: KilogramsPerCubicMeter::new(1_000.0),
        viscosity: PascalSeconds::new(viscosity),
        gravity: MetersPerSecondSquared::new(9.81),
    }
}

/// A 2 by 1 by 0.5 m block, 0.3 m of it under water, pushed sideways at 1.5 m/s: its two wetted sides are 0.6 m² each and
/// take `½ ρ (C/2) A u²` apiece, 789.75 N in all, square to the keel, and 0.15 m under the surface (0.1 m under the middle).
/// Its bottom and its ends rub at the ITTC line's.
#[test]
fn a_block_pushed_sideways_has_a_plates_drag_on_its_wetted_sides() {
    let shell = HydroMesh::cuboid(DVec3::new(2.0, 0.5, 1.0));
    let still = |_: DVec3| Meters::new(0.0);
    let at = (DVec3::Y * -0.05, DQuat::IDENTITY);
    let v = DVec3::Z * 1.5;
    let d = drag(&shell, at, &still, (v, DVec3::ZERO), (&water(1e-3), WHOLE));
    let (force, moment) = d.hold(v, DVec3::ZERO);
    let form = 0.5 * 1_000.0 * PLATE * 0.6 * 1.5 * 1.5;
    let length = 2.0 * (1.0_f64 + 0.0625 + 0.25).sqrt();
    let rub = 0.5 * 1_000.0 * 1.5 * 1.5 * friction_line(1_000.0 * 1.5 * length / 1e-3);
    assert!((form - 789.75).abs() < 1e-9);
    assert!((force.z / (form + rub * (2.0 + 2.0 * 0.3)) - 1.0).abs() < 1e-9, "{force}");
    assert!(force.x.abs() < 1e-9 && force.y.abs() < 1e-9);
    // The sides' and the ends' middle is 0.1 m under the block's, its bottom 0.25 m.
    let want = -0.1 * (form + rub * 0.6) - 0.25 * rub * 2.0;
    assert!((moment.x / want - 1.0).abs() < 1e-9, "{moment} against {want}");
}

/// A 4 by 6 m raft 1 mm thick turning about its long axis at 0.8 rad/s: its two faces take `½ ρ (C/2) ω² ∫ |z|³ dA`
/// each, `2 · ½ ρ (C/2) L B⁴/32 ω²` = 17,971.2 N·m in all, which the sign change across the middle would spoil.
#[test]
fn a_turning_rafts_drag_is_its_cubes_over_the_beam() {
    let shell = HydroMesh::cuboid(DVec3::new(6.0, 1e-3, 4.0));
    let deep = |_: DVec3| Meters::new(50.0);
    let spin = DVec3::X * 0.8;
    let d = drag(&shell, (DVec3::ZERO, DQuat::IDENTITY), &deep, (DVec3::ZERO, spin), (&water(1e-12), WHOLE));
    let (force, moment) = d.hold(DVec3::ZERO, spin);
    let want = 0.5 * 1_000.0 * PLATE * 0.64 * 6.0 * 256.0 / 32.0;
    assert!((want - 17_971.2).abs() < 1e-9);
    assert!((moment.x / want - 1.0).abs() < 1e-4, "{} against {want}", moment.x);
    assert!(force.length() < 1e-6, "{force}");
}

/// With the keel's way counted apart nothing acts along it, and the drag across it is the same.
#[test]
fn a_hulls_way_along_its_keel_is_left_to_its_resistance() {
    let shell = HydroMesh::cuboid(DVec3::new(5.0, 1.0, 2.0));
    let still = |_: DVec3| Meters::new(0.1);
    let at = (DVec3::ZERO, DQuat::from_rotation_y(0.7));
    let (v, w) = (DVec3::new(6.0, 0.0, 0.5), DVec3::new(0.0, 0.2, 0.0));
    let d = drag(&shell, at, &still, (v, w), (&water(1e-3), ACROSS));
    let (force, _) = d.hold(DVec3::X * 6.0, DVec3::ZERO);
    assert!(force.length() < 1e-9, "{force}");
    let (across, _) = d.hold(v, w);
    let (whole, _) = drag(&shell, at, &still, (v, w), (&water(1e-3), WHOLE)).hold(v, w);
    assert!((across.z / whole.z - 1.0).abs() < 0.05 && whole.x > 1_000.0, "{across} against {whole}");
}
