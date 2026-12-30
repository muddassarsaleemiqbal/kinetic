//! Two bodies that the boxes round their shapes already show won't touch before the next search, told without searching their shapes.
//!
//! Most of the pairs that the broad phase hands over never touch: the world's axes fit a turned box badly, and each body's bounds are grown by how far it
//! moves whichever way that is. In a heap of cubes that tumble down, nine pairs in ten were searched in full and found nothing. Two convex shapes are apart if along some
//! direction they are, and for two boxes one of fifteen tells it: the three faces' normals of each, and the nine that are square to an edge of both
//! (Gottschalk, Lin and Manocha, "OBBTree: a hierarchical structure for rapid interference detection", SIGGRAPH 1996, section 5). The line from the one's
//! middle to the other's is tried first, because it alone settles most.
//!
//! How far apart they have to be goes by the direction: a point of b nears a along `n` by no more than the two origins near each other along it, and
//! each side's spin times its farthest point. A cube that falls past another does not near it.

use kn_body::Pose;
use kn_math::{DMat3, DVec3};

use super::MARGIN;
use crate::Now;

/// An edge of each this near to alike, by the square of the sine between them, tells no direction that the faces do not.
const ALIKE: f64 = 1e-12;

/// How far a pair has to be apart, along a direction, never to touch before the next search.
pub(super) enum Need {
    /// This much whichever way, m.
    Any(f64),
    /// The margin, and what they near each other by.
    Nearing {
        /// b's velocity past a, in a's axes, times the search's time, m.
        by: DVec3,
        /// What their spins may add whichever way, m.
        spun: f64,
    },
}

impl Need {
    /// What a fast pair needs over a search's time of `dt`, `a` turned as `pose`.
    ///
    /// Each body goes straight on or round the axis of its screw (`advance.rs`), and round it the way its origin moves turns: within `t` by an angle of `ω t`, which
    /// takes it off its straight line by no more than `|v| ω t² / 2`.
    pub(super) fn nearing((a, pose): (&Now, Pose), b: &Now, dt: f64) -> Self {
        let bent = |n: &Now| 0.5 * n.v.length() * n.w.length() * dt * dt;
        let swung = |n: &Now| n.w.length() * n.reach * dt;
        Self::Nearing {
            by: pose.rotation.conjugate() * (b.v - a.v) * dt,
            spun: swung(a) + swung(b) + bent(a) + bent(b),
        }
    }

    /// Along `n` (a unit vector in a's axes, from a to b), m.
    fn along(&self, n: DVec3) -> f64 {
        match *self {
            Self::Any(reach) => reach,
            Self::Nearing { by, spun } => MARGIN + spun + kn_math::det::max(-by.dot(n), 0.0),
        }
    }
}

/// Whether the boxes of half extents `a` and `b`, `relative` to it, are apart by more than `need` along a direction that tells it. Never true of two that are not; false
/// too for two whose nearest are a corner and an edge or two corners, and that are not much farther apart than that.
pub(super) fn passes((a, b): (DVec3, DVec3), relative: Pose, need: &Need) -> bool {
    let turn = DMat3::from_quat(relative.rotation);
    let t = relative.position;
    let b = [turn.x_axis * b.x, turn.y_axis * b.y, turn.z_axis * b.z];
    // Along `n`, `long` long, from the one to the other.
    let apart = |n: DVec3, long: f64| {
        let across = t.dot(n);
        let gap = across.abs() - a.dot(n.abs()) - b[0].dot(n).abs() - b[1].dot(n).abs() - b[2].dot(n).abs();
        gap > 0.0 && gap > need.along(n * (across.signum() / long)) * long
    };
    if apart(t, t.length()) {
        return true;
    }
    let of_a = [DVec3::X, DVec3::Y, DVec3::Z];
    let of_b = [turn.x_axis, turn.y_axis, turn.z_axis];
    if of_a.iter().chain(&of_b).any(|&n| apart(n, 1.0)) {
        return true;
    }
    of_a.iter().any(|&u| {
        of_b.iter().any(|&v| {
            let n = u.cross(v);
            let long = n.length_squared();
            long > ALIKE && apart(n, kn_math::det::sqrt(long))
        })
    })
}

/// Whether two boxes of half extents `a` and `b`, `relative` to it, stand in one another: along none of the fifteen directions are they apart.
pub(super) fn overlap((a, b): (DVec3, DVec3), relative: Pose) -> bool {
    let turn = DMat3::from_quat(relative.rotation);
    let t = relative.position;
    let (of_a, of_b) = ([DVec3::X, DVec3::Y, DVec3::Z], [turn.x_axis, turn.y_axis, turn.z_axis]);
    let b = [of_b[0] * b.x, of_b[1] * b.y, of_b[2] * b.z];
    let apart = |n: DVec3| {
        t.dot(n).abs() - a.dot(n.abs()) - b[0].dot(n).abs() - b[1].dot(n).abs() - b[2].dot(n).abs() > -INSIDE
    };
    let faces = || of_a.iter().chain(&of_b).any(|&n| apart(n));
    let edges = || of_a.iter().any(|&u| of_b.iter().any(|&v| u.cross(v).length_squared() > ALIKE && apart(u.cross(v))));
    !faces() && !edges()
}

/// How deep two boxes have to stand in one another to be told so whatever the rounding, m.
const INSIDE: f64 = 1e-6;

#[cfg(test)]
mod tests;
