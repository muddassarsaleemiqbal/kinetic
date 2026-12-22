//! Whether a mesh is whole (CK-3).

use bevy::mesh::{Indices, PrimitiveTopology, VertexAttributeValues};
use bevy::prelude::*;

#[cfg(test)]
mod tests;

/// A triangle's height over its longest side under which it has no area to speak of: a single-precision point is no
/// finer.
const THIN: f32 = 1e-6;
/// How far from one a normal's length may be.
const UNIT: f32 = 1e-3;

/// A mesh's triangles, by their points' places in it; `None` for a mesh of anything else (lines, points).
#[must_use]
pub fn triangles(mesh: &Mesh) -> Option<Vec<[usize; 3]>> {
    if mesh.primitive_topology() != PrimitiveTopology::TriangleList {
        return None;
    }
    let at = |i: u32| usize::try_from(i).unwrap_or(usize::MAX);
    let all: Vec<usize> = match mesh.indices() {
        Some(Indices::U32(v)) => v.iter().copied().map(at).collect(),
        Some(Indices::U16(v)) => v.iter().copied().map(usize::from).collect(),
        None => (0..mesh.count_vertices()).collect(),
    };
    Some(all.as_chunks::<3>().0.to_vec())
}

/// A mesh's points.
#[must_use]
pub fn points(mesh: &Mesh) -> &[[f32; 3]] {
    match mesh.attribute(Mesh::ATTRIBUTE_POSITION) {
        Some(VertexAttributeValues::Float32x3(v)) => v,
        _ => &[],
    }
}

fn normals(mesh: &Mesh) -> &[[f32; 3]] {
    match mesh.attribute(Mesh::ATTRIBUTE_NORMAL) {
        Some(VertexAttributeValues::Float32x3(v)) => v,
        _ => &[],
    }
}

/// The first thing wrong with `mesh`, and how many of the same.
#[must_use]
pub fn wrong(mesh: &Mesh) -> Option<String> {
    let (points, normals) = (points(mesh), normals(mesh));
    if points.is_empty() {
        return Some("has no points".to_owned());
    }
    let bad = points.iter().filter(|p| !Vec3::from(**p).is_finite()).count();
    if bad > 0 {
        return Some(format!("has {bad} points that are not numbers"));
    }
    let off = normals.iter().filter(|n| (Vec3::from(**n).length() - 1.0).abs() > UNIT || !Vec3::from(**n).is_finite());
    let off = off.count();
    if off > 0 {
        return Some(format!("has {off} normals of {} not of unit length", normals.len()));
    }
    let triangles = triangles(mesh)?;
    let (mut past, mut thin, mut back) = (0, 0, 0);
    for t in &triangles {
        let [Some(a), Some(b), Some(c)] = t.map(|i| points.get(i).map(|p| Vec3::from(*p))) else {
            past += 1;
            continue;
        };
        let across = (b - a).cross(c - a);
        let longest = (b - a).length_squared().max((c - b).length_squared()).max((a - c).length_squared());
        if across.length() <= THIN * longest {
            thin += 1;
            continue;
        }
        // A smooth normal leans from its triangle's own, never behind it.
        if t.iter().any(|i| normals.get(*i).is_some_and(|n| Vec3::from(*n).dot(across) <= 0.0)) {
            back += 1;
        }
    }
    let of = triangles.len();
    match (past, thin, back) {
        (0, 0, 0) => None,
        (0, 0, n) => Some(format!("has {n} triangles of {of} whose normals face the other way")),
        (0, n, _) => Some(format!("has {n} triangles of {of} without area")),
        (n, ..) => Some(format!("has {n} triangles of {of} with points it does not have")),
    }
}
