//! Drawing shared by the labs: a solver's shape as a mesh, a triangle mesh from points, and metres as the
//! renderer's single precision.

use bevy::asset::RenderAssetUsages;
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::prelude::*;
use kn_geom::Shape;

/// A metre value as the renderer's single precision. Drawing only; the solver stays in f64.
#[expect(clippy::as_conversions, reason = "f64 to f32 for drawing has no lossless conversion; precision loss is fine")]
#[must_use]
pub fn f32_of(x: f64) -> f32 {
    x as f32
}

/// A cone of a radius and a height, standing on its base with its middle at the origin, each side flat. Bevy's own has a
/// normal of no length at its tip.
#[must_use]
pub fn cone([radius, height]: [f32; 2]) -> Mesh {
    let mut mesh = Cone { radius, height }.mesh().resolution(24).build();
    mesh.duplicate_vertices();
    mesh.compute_flat_normals();
    mesh
}

/// A shape's own mesh. Bevy's capsule and cylinder stand along y; the solver's lie along x.
#[must_use]
pub fn shape_mesh(shape: Shape) -> Mesh {
    let lie = Quat::from_rotation_z(-core::f32::consts::FRAC_PI_2);
    match shape {
        Shape::Box { half_extents } => Cuboid::from_size(half_extents.as_vec3() * 2.0).mesh().build(),
        Shape::RoundBox { radius, .. } => round_box(shape.core().as_vec3(), f32_of(radius.value())),
        Shape::Sphere { radius } => Sphere::new(f32_of(radius.value())).mesh().uv(32, 18),
        Shape::Capsule { half_length, radius } => {
            Capsule3d::new(f32_of(radius.value()), f32_of(2.0 * half_length.value())).mesh().build().rotated_by(lie)
        }
        Shape::Cylinder { half_length, radius } => {
            Cylinder::new(f32_of(radius.value()), f32_of(2.0 * half_length.value()))
                .mesh()
                .resolution(48)
                .build()
                .rotated_by(lie)
        }
    }
}

/// A box of half extents `core` grown by `r` all round, smooth: on each face a net whose lines lie on the inner box's edges
/// and, past them, turn round the edge in equal angles to where the next face takes over.
fn round_box(core: Vec3, r: f32) -> Mesh {
    const TURNS: u8 = 4;
    // Each line across a face: which side of the inner box it is on, and how far it leans, tan of the angle.
    let lean = |k: u8| (core::f32::consts::FRAC_PI_4 * f32::from(k) / f32::from(TURNS)).tan();
    let lines: Vec<(f32, f32)> =
        (0..=TURNS).rev().map(|k| (-1.0, -lean(k))).chain((0..=TURNS).map(|k| (1.0, lean(k)))).collect();
    let (mut at, mut normals, mut triangles) = (Vec::new(), Vec::new(), Vec::new());
    for out in [Vec3::X, Vec3::NEG_X, Vec3::Y, Vec3::NEG_Y, Vec3::Z, Vec3::NEG_Z] {
        let u = out.any_orthonormal_vector();
        let v = out.cross(u);
        let base = u32::try_from(at.len()).unwrap_or(0);
        let row = u32::try_from(lines.len()).unwrap_or(1);
        for (j, &(sv, tv)) in (0_u32..).zip(&lines) {
            for (i, &(su, tu)) in (0_u32..).zip(&lines) {
                let n = (out + u * tu + v * tv).normalize();
                at.push(((out + u * su + v * sv) * core + n * r).to_array());
                normals.push(n.to_array());
                if i + 1 < row && j + 1 < row {
                    let k = base + j * row + i;
                    triangles.extend([k, k + 1, k + row + 1, k, k + row + 1, k + row]);
                }
            }
        }
    }
    Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default())
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, at)
        .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, normals)
        .with_inserted_indices(Indices::U32(triangles))
}

/// How thin a triangle is that has no area to speak of, over its longest side squared.
const THIN: f32 = 1e-6;

/// A triangle mesh from positions alone, with flat normals; a triangle without area is left out.
#[must_use]
pub fn flat_mesh(positions: Vec<[f32; 3]>, triangles: Vec<u32>) -> Mesh {
    // One without area, as at the point of a bow, faces nowhere.
    let at = |k: u32| usize::try_from(k).ok().and_then(|k| positions.get(k)).map(|p| Vec3::from(*p));
    let has_area = |t: &&[u32; 3]| {
        let [Some(a), Some(b), Some(c)] = t.map(at) else { return false };
        let longest = (b - a).length_squared().max((c - b).length_squared()).max((a - c).length_squared());
        (b - a).cross(c - a).length() > THIN * longest
    };
    let triangles: Vec<u32> = triangles.as_chunks::<3>().0.iter().filter(has_area).flatten().copied().collect();
    let mut mesh = Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default())
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, positions)
        .with_inserted_indices(Indices::U32(triangles));
    mesh.duplicate_vertices();
    mesh.compute_flat_normals();
    mesh
}

#[cfg(test)]
mod tests {
    use super::flat_mesh;

    #[test]
    fn a_triangle_without_area_is_not_drawn() {
        let points = vec![[0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [2.0, 0.0, 0.0]];
        let mesh = flat_mesh(points, vec![0, 1, 2, 0, 1, 3, 1, 1, 2]);
        assert_eq!(mesh.count_vertices(), 3);
    }
}
