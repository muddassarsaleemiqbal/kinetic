//! A box tank against the hand sums: half full upright, and wall-sided at a heel, where the water's centre moves
//! across by `B² tan φ / (12 d)` and up by `B² tan² φ / (24 d)`.

use kn_hydro::HydroMesh;
use kn_math::{DQuat, DVec3};
use kn_units::{CubicMeters, Meters};

use super::{Compartment, sound};

/// A tank 10 m long (`x`), 2 m deep (`y`) and 4 m wide (`z`), its floor at `y = −1`.
fn tank() -> HydroMesh {
    HydroMesh::cuboid(DVec3::new(10.0, 2.0, 4.0))
}

fn close(a: f64, b: f64, tolerance: f64) -> bool {
    (a - b).abs() <= tolerance * b.abs().max(1.0)
}

#[test]
fn half_full_upright_matches_the_hand_sums() {
    let s = sound(&tank(), (DVec3::ZERO, DQuat::IDENTITY), Meters::new(0.0));
    assert!(close(s.volume.value(), 40.0, 1e-12), "{s:?}");
    assert!(s.centre.distance(DVec3::new(0.0, -0.5, 0.0)) < 1e-12, "{s:?}");
    assert!(close(s.area.value(), 40.0, 1e-12), "{s:?}");
    assert!(s.surface_centre.distance(DVec3::ZERO) < 1e-12, "{s:?}");
    // ∫x² = B L³/12 and ∫z² = L B³/12; rolling about the length sees the second.
    assert!(close(s.moments.xx.value(), 4.0 * 1000.0 / 12.0, 1e-12), "{s:?}");
    assert!(close(s.moments.zz.value(), 10.0 * 64.0 / 12.0, 1e-12), "{s:?}");
    assert!(s.moments.xz.value().abs() < 1e-9, "{s:?}");
    assert!(close(s.moments.about(DVec3::X).value(), 10.0 * 64.0 / 12.0, 1e-12), "{s:?}");
    assert!(close(s.moments.about(DVec3::Z).value(), 4.0 * 1000.0 / 12.0, 1e-12), "{s:?}");
}

#[test]
fn heeled_water_moves_across_by_the_wall_sided_formula() {
    let (phi, depth) = (0.1_f64, 0.6);
    let rotation = DQuat::from_rotation_x(phi);
    let position = DVec3::new(3.0, 1.0, -2.0);
    let tank = Compartment::new(tank(), CubicMeters::new(10.0 * 4.0 * depth));
    let s = tank.sound((position, rotation));
    assert!(close(s.volume.value(), 24.0, 1e-9), "{s:?}");
    // In the tank's own axes the water's centre has moved across, down the heel, and up.
    let body = rotation.inverse() * (s.centre - position);
    let tan = kn_math::det::tan(phi);
    let across = 16.0 * tan / (12.0 * depth);
    let up = -1.0 + 0.5 * depth + 16.0 * tan * tan / (24.0 * depth);
    assert!(close(body.z.abs(), across, 1e-9), "{body:?} against {across}");
    assert!(close(body.y, up, 1e-9), "{body:?} against {up}");
    // The free surface is flat in the world and spans B / cos φ across.
    let width = 4.0 / kn_math::det::cos(phi);
    assert!(close(s.area.value(), 10.0 * width, 1e-9), "{s:?}");
    assert!(close(s.moments.about(DVec3::X).value(), 10.0 * width * width * width / 12.0, 1e-9), "{s:?}");
}

#[test]
fn a_dry_tank_reports_its_floor_and_no_water() {
    let s = Compartment::new(tank(), CubicMeters::new(0.0)).sound((DVec3::ZERO, DQuat::IDENTITY));
    assert!(s.volume.value() < 1e-6, "{s:?}");
    assert!(close(s.level.value(), -1.0, 1e-6), "{s:?}");
    assert!(close(s.area.value(), 40.0, 1e-9), "{s:?}");
}
