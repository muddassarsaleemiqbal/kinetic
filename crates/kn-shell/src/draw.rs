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

/// A triangle mesh from positions alone, with flat normals.
#[must_use]
pub fn flat_mesh(positions: Vec<[f32; 3]>, triangles: Vec<u32>) -> Mesh {
    let mut mesh = Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default())
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, positions)
        .with_inserted_indices(Indices::U32(triangles));
    mesh.duplicate_vertices();
    mesh.compute_flat_normals();
    mesh
}
