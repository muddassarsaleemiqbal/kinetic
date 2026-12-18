//! The shell's tests.

use kn_math::DVec3;

use super::{HydroMesh, MeshError};

/// A 10 × 2 × 4 m box encloses 80 m³ (to 1e-12), outward; a shell wound inward, or naming a missing vertex, is
/// refused.
#[test]
fn a_box_encloses_its_volume_and_a_bad_shell_is_refused() {
    let shell = HydroMesh::cuboid(DVec3::new(10.0, 2.0, 4.0));
    assert!((shell.volume().value() - 80.0).abs() < 1e-12, "{:?}", shell.volume());
    let vertices = shell.vertices().to_vec();
    let inward: Vec<[usize; 3]> = shell_triangles(&shell).into_iter().map(|[a, b, c]| [a, c, b]).collect();
    assert_eq!(HydroMesh::new(vertices.clone(), vec![[0, 1, 9]]), Err(MeshError::Index));
    assert_eq!(HydroMesh::new(vertices, inward), Err(MeshError::Volume));
}

/// The box's triangles as vertex indices, found back from their positions.
fn shell_triangles(shell: &HydroMesh) -> Vec<[usize; 3]> {
    let find = |p: DVec3| shell.vertices().iter().position(|&v| v == p).unwrap_or(0);
    shell.triangles().map(|t| t.map(find)).collect()
}
