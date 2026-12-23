//! Wheel arches: a vehicle's body is one box to the solver, and drawn as that it hides the wheels under it. So it is drawn cut
//! out where its wheels are, and the solver's box stays as it is.

use bevy::prelude::*;
use kn_math::DVec3;
use kn_physics::{Pose, Shape};
use kn_shell::draw::f32_of;

/// What is left free before and behind a wheel, over it and beside it, m: it steers and springs.
const FREE: DVec3 = DVec3::new(0.06, 0.09, 0.04);
/// The least a piece of the body is thick, m.
const THIN: f64 = 0.05;

/// The pieces of a body of half extents `h` with its `wheels` cut out, each by its middle and its size; nothing where they hide in no
/// part of it. A wheel is where it is in the body's frame, its radius and its width.
fn pieces(h: DVec3, wheels: &[(DVec3, [f64; 2])]) -> Vec<[DVec3; 2]> {
    let hidden = |&&(at, [r, w]): &&(DVec3, [f64; 2])| {
        at.x.abs() < h.x + r && at.y - r < h.y && at.y + r > -h.y && at.z.abs() - 0.5 * w < h.z
    };
    let hidden: Vec<_> = wheels.iter().filter(hidden).collect();
    let inner = hidden.iter().fold(h.z, |z, (at, [_, w])| z.min(at.z.abs() - 0.5 * w - FREE.z)).max(THIN);
    if hidden.is_empty() || inner >= h.z {
        return Vec::new();
    }
    let top = hidden.iter().fold(-h.y, |y, (at, [r, _])| y.max(at.y + r + FREE.y));
    let top = if top > h.y - THIN { h.y } else { top };
    let mut wells: Vec<[f64; 2]> = hidden.iter().map(|(at, [r, _])| [at.x - r - FREE.x, at.x + r + FREE.x]).collect();
    wells.sort_by(|a, b| a[0].total_cmp(&b[0]));
    let mut out = Vec::new();
    let mut piece = |[from, to]: [f64; 2], [low, high]: [f64; 2], half: f64| {
        if to - from > 1e-3 && high - low > 1e-3 {
            let middle = DVec3::new(0.5 * (from + to), 0.5 * (low + high), 0.0);
            out.push([middle, DVec3::new(to - from, high - low, 2.0 * half)]);
        }
    };
    piece([-h.x, h.x], [top, h.y], h.z);
    let mut at = -h.x;
    for [from, to] in wells {
        let (from, to) = (from.clamp(at, h.x), to.clamp(at, h.x));
        // What is left of its side between two wheels close together is no panel.
        let side = if from - at > 2.0 * THIN { h.z } else { inner };
        piece([at, from], [-h.y, top], side);
        piece([from, to], [-h.y, top], inner);
        at = to;
    }
    piece([at, h.x], [-h.y, top], h.z);
    out
}

/// The body of `shape` at `pose` of a rail vehicle as drawn: its floor over the wheels under it, whose middles are at `axles` and which are `radius` with their flanges;
/// nothing where it is no higher than they are, or stands over them as it is.
pub(super) fn raised(shape: &Shape, pose: &Pose, axles: impl Iterator<Item = DVec3>, radius: f64) -> Option<Mesh> {
    let Shape::Box { half_extents: h } = *shape else { return None };
    let back = pose.rotation.inverse();
    let under = axles.map(|at| back * (at - pose.position)).filter(|at| at.x.abs() < h.x && at.z.abs() < h.z);
    // The bogies' springs move, and the train is on level track when it is built.
    let floor = under.map(|at| at.y + radius + FREE.y).reduce(f64::max)?;
    if floor <= -h.y || floor > h.y - THIN {
        return None;
    }
    let size = DVec3::new(2.0 * h.x, h.y - floor, 2.0 * h.z).as_vec3();
    let middle = Vec3::Y * f32_of(0.5 * (h.y + floor));
    Some(Cuboid::from_size(size).mesh().build().translated_by(middle))
}

/// The body of `shape` at `pose` as drawn, its `wheels` cut out of it; nothing where it hides none of them.
pub(super) fn mesh(shape: &Shape, pose: &Pose, wheels: impl Iterator<Item = (DVec3, [f64; 2])>) -> Option<Mesh> {
    let Shape::Box { half_extents } = *shape else { return None };
    let back = pose.rotation.inverse();
    let near = half_extents.length();
    let wheels: Vec<_> = wheels
        .map(|(at, size)| (back * (at - pose.position), size))
        .filter(|(at, size)| at.length() < near + size[0])
        .collect();
    let mut all = pieces(half_extents, &wheels).into_iter().map(|[at, size]| {
        Cuboid::new(f32_of(size.x), f32_of(size.y), f32_of(size.z)).mesh().build().translated_by(at.as_vec3())
    });
    let mut mesh = all.next()?;
    for piece in all {
        // The same attributes in each: they always join.
        let _ = mesh.merge(&piece);
    }
    Some(mesh)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A car of 4.6 by 0.9 by 1.8 m on four 0.32 m wheels keeps its roof whole and its sides but at the wheels; one whose wheels stand
    /// outside it is left as it is.
    #[test]
    fn a_body_is_cut_out_round_its_wheels() {
        let h = DVec3::new(2.3, 0.45, 0.9);
        let wheels =
            |z: f64| [(1.3, z), (1.3, -z), (-1.3, z), (-1.3, -z)].map(|(x, z)| (DVec3::new(x, -0.35, z), [0.32, 0.2]));
        let cut = pieces(h, &wheels(0.75));
        for (at, [r, w]) in wheels(0.75) {
            let inside = |[middle, size]: &[DVec3; 2]| {
                let away = (at - *middle).abs() - 0.5 * *size;
                away.x < r && away.y < r && away.z < 0.5 * w
            };
            assert!(!cut.iter().any(inside), "a piece covers the wheel at {at}");
        }
        let volume: f64 = cut.iter().map(|[_, s]| s.x * s.y * s.z).sum();
        assert!((0.7..0.95).contains(&(volume / (8.0 * h.x * h.y * h.z))), "{volume}");
        assert!(pieces(h, &wheels(1.1)).is_empty());
    }
}
