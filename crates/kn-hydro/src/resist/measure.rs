//! A hull's particulars measured from its own wetted shell, so a builder's hull needs nothing typed in (R1).
//!
//! The shell is clipped at the surface as for its pressure (`crate::wet`), and from the wetted pieces, with `x̂` the
//! direction of travel on the level and `ẑ` across it:
//!
//! - waterline length `L` and beam `B` are the waterline's extents along `x̂` and `ẑ`, and draft `T` the deepest
//!   wetted point;
//! - the waterplane area `A_WP` is the area the waterline encloses, `½ |Σ (a × b) · ŷ|` over its segments;
//! - the midship section area `A_M` is the wetted shell's cut by the plane across `x̂` at mid-length, summed the same
//!   way about a point on the waterline, so the closing waterline edge adds nothing;
//! - `C_M = A_M / (B T)`, `C_P = ∇ / (A_M L)`, `C_WP = A_WP / (L B)`, and `lcb` the centre of buoyancy's distance
//!   forward of mid-length in per cent of `L` (Molland, Turnock & Hudson 2017, ch. 3);
//! - the immersed transom area `A_T` is the wetted area facing within 45° of straight aft, projected on the section
//!   plane: a flat stern below the water. A stern that rises clear of the water has none.
//!
//! The section and waterline are taken on the surface as it lies under the hull's origin, so on a wave they describe
//! the hull in the water plane there.

use kn_math::{DQuat, DVec3, det};
use kn_units::{CubicMeters, KilogramsPerCubicMeter, Meters, MetersPerSecondSquared, SquareMeters};

use super::Hull;
use crate::{HydroMesh, wet, wet::Piece, wet::clip};

/// How far from straight aft a wetted face still counts as transom: `cos 45°`.
const TRANSOM_FACING: f64 = core::f64::consts::FRAC_1_SQRT_2;

/// The particulars of `shell` placed at `position` turned by `rotation`, under a surface whose height at a point's
/// `(x, z)` is `surface`, moving along `heading` (world axes; its level part is used). `None` when the shell is dry,
/// or `heading` has no level part.
#[must_use]
pub fn measure(
    shell: &HydroMesh,
    (position, rotation): (DVec3, DQuat),
    surface: &impl Fn(DVec3) -> Meters,
    heading: DVec3,
) -> Option<Hull> {
    let ahead = DVec3::new(heading.x, 0.0, heading.z).try_normalize()?;
    let across = ahead.cross(DVec3::Y);
    let unit = (KilogramsPerCubicMeter::new(1.0), MetersPerSecondSquared::new(1.0));
    let wetted = wet(shell, (position, rotation), unit, surface, position);
    let pieces = pieces(shell, (position, rotation), surface);
    let line = waterline(&pieces);
    let (aft, fore) = extent(line.iter().flatten(), ahead)?;
    let (port, starboard) = extent(line.iter().flatten(), across)?;
    let (length, beam) = (fore - aft, starboard - port);
    let draft = pieces.iter().flat_map(|(_, d)| d.iter().copied()).fold(0.0, det::max);
    let volume = wetted.volume.value();
    if length <= 0.0 || beam <= 0.0 || draft <= 0.0 || volume <= 0.0 {
        return None;
    }
    let middle = ahead * (0.5 * (aft + fore));
    let level = DVec3::new(middle.x, surface(middle).value(), middle.z);
    let waterplane = 0.5 * line.iter().map(|[a, b]| (*a - level).cross(*b - level).y).sum::<f64>().abs();
    let section = section(&pieces, level, ahead);
    if section <= 0.0 {
        return None;
    }
    Some(Hull {
        length: Meters::new(length),
        beam: Meters::new(beam),
        draft: Meters::new(draft),
        volume: CubicMeters::new(volume),
        wetted: wetted.area,
        prismatic: volume / (section * length),
        midship: section / (beam * draft),
        waterplane: waterplane / (length * beam),
        centre: 100.0 * (wetted.centre - level).dot(ahead) / length,
        transom: SquareMeters::new(transom(&pieces, ahead)),
    })
}

/// The wetted pieces of the placed shell.
fn pieces(shell: &HydroMesh, (position, rotation): (DVec3, DQuat), surface: &impl Fn(DVec3) -> Meters) -> Vec<Piece> {
    shell
        .triangles()
        .flat_map(|triangle| {
            let world = triangle.map(|v| position + rotation * v);
            let depth = world.map(|v| surface(v).value() - v.y);
            clip(world, depth).into_iter().flatten()
        })
        .collect()
}

/// The waterline's segments, each in the order its piece's winding takes it.
fn waterline(pieces: &[Piece]) -> Vec<[DVec3; 2]> {
    let mut line = Vec::new();
    for ([v0, v1, v2], [d0, d1, d2]) in pieces {
        for (a, b, da, db) in [(v0, v1, d0, d1), (v1, v2, d1, d2), (v2, v0, d2, d0)] {
            if *da <= 0.0 && *db <= 0.0 {
                line.push([*a, *b]);
            }
        }
    }
    line
}

/// The least and greatest of `points` along `axis`.
fn extent<'a>(points: impl Iterator<Item = &'a DVec3>, axis: DVec3) -> Option<(f64, f64)> {
    points.map(|p| p.dot(axis)).fold(None, |range, s| match range {
        None => Some((s, s)),
        Some((lo, hi)) => Some((det::min(lo, s), det::max(hi, s))),
    })
}

/// The area of the wetted shell's cut by the plane through `level` across `ahead`, summed about `level`.
fn section(pieces: &[Piece], level: DVec3, ahead: DVec3) -> f64 {
    let mut twice = 0.0;
    for ([v0, v1, v2], _) in pieces {
        let [s0, s1, s2] = [v0, v1, v2].map(|v| (*v - level).dot(ahead));
        let mut ends = Vec::with_capacity(2);
        for (a, b, sa, sb) in [(v0, v1, s0, s1), (v1, v2, s1, s2), (v2, v0, s2, s0)] {
            if (sa < 0.0) != (sb < 0.0) {
                ends.push(*a + (*b - *a) * (sa / (sa - sb)));
            }
        }
        if let [a, b] = ends.as_slice() {
            // The cut runs along the outward normal crossed with the plane's normal, the same way round for every
            // piece of the boundary.
            let normal = (*v1 - *v0).cross(*v2 - *v0);
            let (a, b) = if (*b - *a).dot(normal.cross(ahead)) >= 0.0 { (*a, *b) } else { (*b, *a) };
            twice += (a - level).cross(b - level).dot(ahead);
        }
    }
    0.5 * twice.abs()
}

/// The wetted area facing within 45° of straight aft, projected across `ahead`.
fn transom(pieces: &[Piece], ahead: DVec3) -> f64 {
    pieces
        .iter()
        .map(|([v0, v1, v2], _)| {
            let area_normal = (*v1 - *v0).cross(*v2 - *v0) * 0.5;
            let facing = -area_normal.dot(ahead);
            if facing >= TRANSOM_FACING * area_normal.length() { facing } else { 0.0 }
        })
        .sum()
}

#[cfg(test)]
mod tests;
