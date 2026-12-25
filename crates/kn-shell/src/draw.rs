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

/// A shape's own mesh, a cylinder's without its mark. Bevy's capsule stands along y; the solver's lie along x.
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
        Shape::Cylinder { half_length, radius } => drum([f32_of(half_length.value()), f32_of(radius.value())], 1.0),
        Shape::Wedge { half_extents, taper } => {
            wedge_mesh(half_extents.as_vec3(), f32_of(taper.value()), f32_of(shape.centroid_rise()))
        }
    }
}

/// A trapezoidal prism by its wide face's half width, half height and half depth, how much narrower each side of its
/// `+y` face is, and how far its centre of mass lies from the middle of its height: eight corners and twelve
/// triangles, each wound so that it faces out of the solid. A knife-edged wedge leaves two of them without area,
/// which [`flat_mesh`] drops.
fn wedge_mesh(half: Vec3, taper: f32, rise: f32) -> Mesh {
    let narrow = (half.x - taper).max(0.0);
    let mut at: Vec<[f32; 3]> = Vec::with_capacity(8);
    for &z in &[-half.z, half.z] {
        for &(x, y) in &[(-half.x, -half.y), (half.x, -half.y), (-narrow, half.y), (narrow, half.y)] {
            at.push([x, y - rise, z]);
        }
    }
    let corner = |i: u32| at.get(usize::try_from(i).unwrap_or(0)).copied().map_or(Vec3::ZERO, Vec3::from_array);
    let mut triangles = Vec::with_capacity(36);
    let faces: [[u32; 4]; 6] = [
        [0, 1, 3, 2], // -z
        [4, 5, 7, 6], // +z
        [0, 1, 5, 4], // -y, the wide face
        [2, 3, 7, 6], // +y, the narrow one
        [0, 2, 6, 4], // -x
        [1, 3, 7, 5], // +x
    ];
    for [a, b, c, d] in faces {
        for [i, j, k] in [[a, b, c], [a, c, d]] {
            let out = (corner(j) - corner(i)).cross(corner(k) - corner(i));
            let middle = (corner(i) + corner(j) + corner(k)) / 3.0;
            // The solid's own middle is the origin less the rise, so a face points out when its normal leads away.
            let away = middle - Vec3::new(0.0, -rise, 0.0);
            if out.dot(away) >= 0.0 { triangles.extend([i, j, k]) } else { triangles.extend([i, k, j]) }
        }
    }
    flat_mesh(at, triangles)
}

/// Sides a drum is drawn with, and how many of them its mark takes.
const SIDES: u16 = 48;
const MARKED: u16 = 3;

/// A cylinder along `x` by its half length and its radius, m, with a mark by which its turning shows (`PLAN.md` §14.2): one
/// wedge of its two faces, and the strip of its side between them, in its paint's colour times `mark`. A plain cylinder
/// looks the same however it is turned.
#[must_use]
pub fn drum([half, radius]: [f32; 2], mark: f32) -> Mesh {
    let (mut at, mut normals, mut colours, mut triangles) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    let round = |k: u16| {
        let (sin, cos) = (core::f32::consts::TAU * f32::from(k % SIDES) / f32::from(SIDES)).sin_cos();
        Vec3::new(0.0, cos, sin)
    };
    for k in 0..SIDES {
        let shade = if k < MARKED { mark } else { 1.0 };
        let (from, to) = (round(k), round(k + 1));
        let (near, far) = (Vec3::X * -half, Vec3::X * half);
        // Each side its own points, so that the mark's edge is sharp: the strip, then a wedge of each face.
        let mut put = |points: &[(Vec3, Vec3)], corners: &[u32]| {
            let base = u32::try_from(at.len()).unwrap_or(0);
            for (p, n) in points {
                at.push(p.to_array());
                normals.push(n.to_array());
                colours.push([shade, shade, shade, 1.0]);
            }
            triangles.extend(corners.iter().map(|c| base + c));
        };
        let strip = [(near + from * radius, from), (far + from * radius, from)];
        let next = [(far + to * radius, to), (near + to * radius, to)];
        put(&[strip, next].concat(), &[0, 2, 1, 0, 3, 2]);
        put(&[(far, Vec3::X), (far + from * radius, Vec3::X), (far + to * radius, Vec3::X)], &[0, 1, 2]);
        put(&[(near, -Vec3::X), (near + from * radius, -Vec3::X), (near + to * radius, -Vec3::X)], &[0, 2, 1]);
    }
    Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default())
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, at)
        .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, normals)
        .with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, colours)
        .with_inserted_indices(Indices::U32(triangles))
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
    use bevy::mesh::VertexAttributeValues;

    use super::*;

    /// A drum's triangles face out, as its normals do, and its mark is on one side of it only: turned by any part of a turn,
    /// it looks different.
    #[test]
    fn a_drum_faces_out_and_carries_a_mark() {
        let mesh = drum([0.4, 1.0], 0.5);
        let read = |of| match mesh.attribute(of) {
            Some(VertexAttributeValues::Float32x3(v)) => v.iter().map(|p| Vec3::from(*p)).collect::<Vec<_>>(),
            _ => Vec::new(),
        };
        let (at, normals) = (read(Mesh::ATTRIBUTE_POSITION), read(Mesh::ATTRIBUTE_NORMAL));
        let corners: Vec<usize> = mesh.indices().unwrap().iter().collect();
        assert_eq!(corners.len(), 3 * 4 * usize::from(SIDES));
        for t in corners.as_chunks::<3>().0 {
            let [a, b, c] = t.map(|k| at[k]);
            let out = (b - a).cross(c - a);
            assert!(out.length() > 1e-4 && t.iter().all(|k| out.dot(normals[*k]) > 0.9 * out.length()), "{a} {b} {c}");
        }
        let Some(VertexAttributeValues::Float32x4(colours)) = mesh.attribute(Mesh::ATTRIBUTE_COLOR) else { panic!() };
        let marked: Vec<Vec3> = colours.iter().zip(&at).filter(|(c, _)| c[0] < 1.0).map(|(_, p)| *p).collect();
        assert_eq!(marked.len(), 10 * usize::from(MARKED));
        assert!(marked.iter().all(|p| p.z >= 0.0 && p.y >= 0.0));
    }

    #[test]
    fn a_triangle_without_area_is_not_drawn() {
        let points = vec![[0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [2.0, 0.0, 0.0]];
        let mesh = flat_mesh(points, vec![0, 1, 2, 0, 1, 3, 1, 1, 2]);
        assert_eq!(mesh.count_vertices(), 3);
    }
}
