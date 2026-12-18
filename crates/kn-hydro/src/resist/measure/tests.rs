//! A hull's particulars measured from its shell, against shapes whose particulars are known by hand.

use kn_math::{DQuat, DVec3};
use kn_units::Meters;

use super::measure;
use crate::HydroMesh;

fn near(actual: f64, expected: f64) -> bool {
    (actual - expected).abs() <= 1e-9 * expected.abs().max(1.0)
}

#[test]
fn a_box_barge_is_full_in_every_coefficient_and_all_transom_aft() {
    // 12 m long (x), 3.6 m beam (z), 2 m deep, floating 0.8 m deep, turned 30° and heading along its own x.
    let shell = HydroMesh::cuboid(DVec3::new(12.0, 2.0, 3.6));
    let rotation = DQuat::from_rotation_y(0.6);
    let pose = (DVec3::new(3.0, 0.2, -4.0), rotation);
    let hull = measure(&shell, pose, &|_| Meters::new(0.0), rotation * DVec3::X).unwrap_or_else(|| unreachable!());
    assert!(near(hull.length.value(), 12.0), "{hull:?}");
    assert!(near(hull.beam.value(), 3.6));
    assert!(near(hull.draft.value(), 0.8));
    assert!(near(hull.volume.value(), 12.0 * 3.6 * 0.8));
    assert!(near(hull.wetted.value(), 12.0 * 3.6 + 2.0 * 12.0 * 0.8 + 2.0 * 3.6 * 0.8));
    for coefficient in [hull.prismatic, hull.midship, hull.waterplane] {
        assert!(near(coefficient, 1.0), "{hull:?}");
    }
    assert!(hull.centre.abs() < 1e-9);
    assert!(near(hull.transom.value(), 3.6 * 0.8));
    // Trimmed bow down, its centre of buoyancy moves forward of mid-length.
    let trimmed = (DVec3::new(3.0, 0.2, -4.0), rotation * DQuat::from_rotation_z(-0.02));
    let bow_down =
        measure(&shell, trimmed, &|_| Meters::new(0.0), rotation * DVec3::X).unwrap_or_else(|| unreachable!());
    assert!(bow_down.centre > 1.0, "{bow_down:?}");
}

#[test]
fn a_v_section_hull_has_half_its_box_in_section_and_its_beam_at_the_waterline() {
    // A 12 m prism of V section, keel 1 m below the water and 3.6 m wide 2 m up: at the waterline 1.8 m wide, its
    // section a triangle of ½ · 1.8 · 1 = 0.9 m², so C_M = 0.5, C_P = C_WP = 1, and the aft triangle is all transom.
    let mut vertices = Vec::new();
    for x in [-6.0, 6.0] {
        vertices.extend([DVec3::new(x, -1.0, 0.0), DVec3::new(x, 1.0, -1.8), DVec3::new(x, 1.0, 1.8)]);
    }
    let triangles = vec![[0, 2, 1], [3, 4, 5], [0, 1, 4], [0, 4, 3], [0, 3, 5], [0, 5, 2], [1, 2, 5], [1, 5, 4]];
    let shell = HydroMesh::new(vertices, triangles).unwrap_or_else(|_| unreachable!());
    let hull = measure(&shell, (DVec3::ZERO, DQuat::IDENTITY), &|_| Meters::new(0.0), DVec3::X)
        .unwrap_or_else(|| unreachable!());
    let slant = (0.9_f64 * 0.9 + 1.0).sqrt();
    assert!(near(hull.length.value(), 12.0), "{hull:?}");
    assert!(near(hull.beam.value(), 1.8));
    assert!(near(hull.draft.value(), 1.0));
    assert!(near(hull.volume.value(), 0.9 * 12.0));
    assert!(near(hull.wetted.value(), 2.0 * 12.0 * slant + 2.0 * 0.9));
    assert!(near(hull.midship, 0.5));
    assert!(near(hull.prismatic, 1.0));
    assert!(near(hull.waterplane, 1.0));
    assert!(near(hull.transom.value(), 0.9));
    // Dry, it has none.
    let high = (DVec3::Y * 5.0, DQuat::IDENTITY);
    assert!(measure(&shell, high, &|_| Meters::new(0.0), DVec3::X).is_none());
}
