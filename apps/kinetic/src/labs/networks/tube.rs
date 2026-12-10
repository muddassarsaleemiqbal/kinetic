//! A conductor's tube: a round section swept along a smooth curve through its points (a centripetal-free,
//! uniform Catmull-Rom spline), its texture's u the arc length in metres so a pattern can travel along it at a
//! true speed, and v the way round.

use bevy::asset::RenderAssetUsages;
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::prelude::*;
use kn_math::DVec3;

use crate::labs::draw::f32_of;

/// Sides round the tube.
const SIDES: u32 = 10;
/// The longest a spline piece may be, m.
const PIECE: f64 = 0.02;

/// The curve through `points`, sampled every couple of centimetres.
pub(super) fn curve(points: &[DVec3]) -> Vec<DVec3> {
    let n = points.len();
    let at = |i: usize| points.get(i.min(n.saturating_sub(1))).copied().unwrap_or(DVec3::ZERO);
    let mut out = Vec::new();
    for i in 0..n.saturating_sub(1) {
        let (p0, p1, p2) = (at(i.saturating_sub(1)), at(i), at(i + 1));
        let p3 = if i + 2 < n { at(i + 2) } else { p2 + (p2 - p1) };
        let p0 = if i == 0 { p1 - (p2 - p1) } else { p0 };
        let pieces = libm::ceil((p2 - p1).length() / PIECE).clamp(1.0, 400.0);
        let mut k = 0.0;
        while k < pieces {
            let t = k / pieces;
            let (t2, t3) = (t * t, t * t * t);
            out.push(
                0.5 * ((2.0 * p1)
                    + (p2 - p0) * t
                    + (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * t2
                    + (3.0 * p1 - p0 - 3.0 * p2 + p3) * t3),
            );
            k += 1.0;
        }
    }
    out.push(at(n.saturating_sub(1)));
    out
}

/// The tube of `radius` along the curve through `points`.
pub(super) fn mesh(points: &[DVec3], radius: f64) -> Mesh {
    let line = curve(points);
    let (mut positions, mut normals, mut uvs, mut indices) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    let mut length = 0.0;
    // A frame carried along the curve by parallel transport, so the tube does not twist.
    let first = line.get(1).copied().unwrap_or(DVec3::X) - line.first().copied().unwrap_or(DVec3::ZERO);
    let mut tangent = first.normalize_or(DVec3::X);
    let mut side = tangent.any_orthonormal_vector();
    for (k, p) in line.iter().enumerate() {
        if k > 0
            && let Some(prev) = line.get(k - 1)
        {
            length += (*p - *prev).length();
        }
        let next = line.get(k + 1).copied().unwrap_or(*p) - line.get(k.saturating_sub(1)).copied().unwrap_or(*p);
        let t = next.normalize_or(tangent);
        let turn = kn_math::DQuat::from_rotation_arc(tangent, t);
        side = (turn * side).normalize_or(t.any_orthonormal_vector());
        tangent = t;
        let up = tangent.cross(side);
        for s in 0..=SIDES {
            let a = core::f64::consts::TAU * f64::from(s) / f64::from(SIDES);
            let n = side * libm::cos(a) + up * libm::sin(a);
            positions.push((*p + n * radius).as_vec3().to_array());
            normals.push(n.as_vec3().to_array());
            uvs.push([f32_of(length), f32_of(f64::from(s) / f64::from(SIDES))]);
        }
    }
    let rings = u32::try_from(line.len()).unwrap_or(0);
    let stride = SIDES + 1;
    for r in 0..rings.saturating_sub(1) {
        for s in 0..SIDES {
            let (a, b) = (r * stride + s, (r + 1) * stride + s);
            indices.extend([a, a + 1, b, a + 1, b + 1, b]);
        }
    }
    Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default())
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, positions)
        .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, normals)
        .with_inserted_attribute(Mesh::ATTRIBUTE_UV_0, uvs)
        .with_inserted_indices(Indices::U32(indices))
}

/// The number of triangles in a tube along `points`, for the overlay.
pub(super) fn triangles(points: &[DVec3]) -> usize {
    let rings = curve(points).len().saturating_sub(1);
    rings * usize::try_from(SIDES).unwrap_or(0) * 2
}
