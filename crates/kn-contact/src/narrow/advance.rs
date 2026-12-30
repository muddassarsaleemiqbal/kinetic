//! Whether a pair found only within the search's speculative reach comes within the margin over the search's time,
//! by conservative advancement along the bodies' paths (#74).
//!
//! A pair is searched out to where its bodies could close over the search's time at their fastest
//! (`MARGIN + speed × dt`), and every point found is held as a plane, its normal fixed. Where the closest features
//! are not the ones that will meet, the plane is a ghost: a cube on a hub spinning at 120 rad/s, its leading face
//! 59 mm short of a block's corner that its circle never reaches, had a point between its face and the corner, and the
//! face's plane, carried forward as the cube moved, met the corner (`kn-physics` test
//! `a_hub_spinning_past_a_block_is_not_struck`). Ghost points of this kind are a known cost of speculative contacts
//! (Catto, "Speculative contacts: a continuous collision detection approach", GDC 2011).
//!
//! So a fast pair whose points are all beyond the margin keeps them only if its bodies' motion brings the shapes
//! within the margin over the search's time. Each body's motion is extrapolated from its velocities two ways, each
//! exact for one kind of body: its origin straight on at its velocity and its spin steady (a free body, without
//! gravity's or the nutation's second-order part; Goldstein, *Classical Mechanics*, 3rd ed., section 5.6), and a
//! steady screw about the axis its velocities give (a link turning on a joint to a parent at rest; Chasles's theorem,
//! Murray, Li and Sastry, *A Mathematical Introduction to Robotic Manipulation*, 1994, section 2.3). The points are
//! dropped only where neither brings the shapes within the margin, which the same margin leaves for what a
//! first-order extrapolation misses, as the search's reach does. Each extrapolation is followed by conservative
//! advancement: from a separation `d`, no point of either body closes on the other faster than the sum of the bounds
//! on their points' speeds, so the shapes are at least the margin apart until `(d − margin) / rate` later (Mirtich,
//! *Impulse-based dynamic simulation of rigid body systems*, PhD thesis, UC Berkeley, 1996, section 2.4).

use kn_body::Pose;
use kn_math::{DQuat, DVec3};
use parry3d_f64::math::Pose as PPose;
use parry3d_f64::query::{DefaultQueryDispatcher, QueryDispatcher};
use parry3d_f64::shape::Shape as PShape;

use super::MARGIN;
use super::passing::{Need, overlap, passes};
use crate::Now;

/// The most advances taken before a pair is kept undecided.
const ADVANCES: usize = 32;

/// How a body's motion is extrapolated from its velocities (the module's doc).
#[derive(Clone, Copy)]
enum Path {
    /// Its origin straight on, its spin steady about it.
    Free,
    /// A steady screw about the axis its velocities give.
    Screw,
}

/// The turn by `w t`, its angle's sine and cosine taken deterministically.
fn turn(w: DVec3, t: f64) -> DQuat {
    let rate = w.length();
    if rate <= 0.0 {
        return DQuat::IDENTITY;
    }
    let (s, c) = kn_math::det::sin_cos(0.5 * rate * t);
    let axis = w / rate;
    DQuat::from_xyzw(axis.x * s, axis.y * s, axis.z * s, c)
}

/// For a screw: a point on its axis (the point whose velocity is along the spin, `o + ω × v / |ω|²`) and its velocity
/// along the axis. `None` with no spin.
fn axis(now: &Now, origin: DVec3) -> Option<(DVec3, DVec3)> {
    let w2 = now.w.length_squared();
    (w2 > 0.0).then(|| (origin + now.w.cross(now.v) / w2, now.w * (now.w.dot(now.v) / w2)))
}

/// The body's pose `t` after the search, along `path`.
fn pose_at(now: &Now, pose: Pose, path: Path, t: f64) -> Pose {
    let q = turn(now.w, t);
    match (path, axis(now, pose.position)) {
        (Path::Screw, Some((c, along))) => Pose::new(c + q * (pose.position - c) + along * t, q * pose.rotation),
        _ => Pose::new(pose.position + now.v * t, q * pose.rotation),
    }
}

/// The fastest any of the body's points moves along `path`: `|v| + |ω| r` straight on; about a screw, its speed along
/// the axis and its spin times its farthest point's distance from the axis (`|ω × v| / |ω|` to the origin, plus the
/// reach).
fn fastest(now: &Now, path: Path) -> f64 {
    match (path, axis(now, DVec3::ZERO)) {
        (Path::Screw, Some((c, along))) => along.length() + now.w.length() * (c.length() + now.reach),
        _ => now.v.length() + now.w.length() * now.reach,
    }
}

/// Whether the shapes come within the margin within `dt` along `path`, by conservative advancement; undecided after
/// [`ADVANCES`] advances, or where the distance cannot be found, counts as coming.
fn comes(sides: [(&Now, Pose, &dyn PShape); 2], path: Path, dt: f64) -> bool {
    let [(na, pa, sa), (nb, pb, sb)] = sides;
    let rate = fastest(na, path) + fastest(nb, path);
    let mut t = 0.0;
    for _ in 0..ADVANCES {
        let rel = pose_at(na, pa, path, t).inverse().compose(&pose_at(nb, pb, path, t));
        let pos12 = PPose::from_parts(rel.position, rel.rotation);
        let Ok(found) = DefaultQueryDispatcher.distance(&pos12, sa, sb) else { return true };
        if found.distance <= MARGIN {
            return true;
        }
        if rate <= 0.0 {
            return false;
        }
        t += (found.distance - MARGIN) / rate;
        if t > dt {
            return false;
        }
    }
    true
}

/// How many parts of the search's time the boxes round the shapes are looked at in.
const PARTS: u32 = 4;

/// What the boxes round the shapes tell of [`comes`] without a search for the distance: they don't if in every part of the time the boxes pass one another by
/// ([`passes`]), and they do if the shapes are those boxes (`true` of `boxes`) and stand in one another at the end of a part. `None` where neither is so.
fn told([(na, pa, ha), (nb, pb, hb)]: [(&Now, Pose, DVec3); 2], boxes: bool, path: Path, dt: f64) -> Option<bool> {
    let part = dt / f64::from(PARTS);
    let at = |k: u32| {
        let t = part * f64::from(k);
        (pose_at(na, pa, path, t), pose_at(nb, pb, path, t))
    };
    // Round a screw's axis its velocity turns with it.
    let going = |n: &Now, k: u32| match path {
        Path::Free => *n,
        Path::Screw => Now { v: turn(n.w, part * f64::from(k)) * n.v, ..*n },
    };
    let mut pass = true;
    for k in 0..PARTS {
        let (a, b) = at(k);
        let relative = a.inverse().compose(&b);
        pass = pass && passes((ha, hb), relative, &Need::nearing((&going(na, k), a), &going(nb, k), part));
        if !pass {
            if !boxes {
                return None;
            }
            let (a, b) = at(k + 1);
            if overlap((ha, hb), a.inverse().compose(&b)) {
                return Some(true);
            }
        }
    }
    pass.then_some(false)
}

/// Whether the pair comes within the margin within `dt` along either extrapolation of its bodies' motion; each body's half extents with it, and whether both are plain
/// boxes of them.
pub(super) fn comes_within_margin(
    sides: [(&Now, Pose, &dyn PShape); 2],
    (halves, boxes): ([DVec3; 2], bool),
    dt: f64,
) -> bool {
    let [(na, pa, _), (nb, pb, _)] = sides;
    let [ha, hb] = halves;
    let told = [Path::Free, Path::Screw].map(|path| (path, told([(na, pa, ha), (nb, pb, hb)], boxes, path, dt)));
    if told.iter().any(|(_, told)| *told == Some(true)) {
        return true;
    }
    told.into_iter().any(|(path, told)| told.is_none() && comes(sides, path, dt))
}
