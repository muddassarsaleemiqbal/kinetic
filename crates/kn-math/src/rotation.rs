//! Rotation vectors (the logarithm of a unit quaternion), robust where `acos` is not.

use glam::{DQuat, DVec3};

use crate::det;

/// The rotation vector (axis times angle, the shorter way round) of a unit quaternion. Uses `2 atan2(|v|, w)`,
/// which stays finite and accurate near the identity where `2 acos(w)` loses precision or returns NaN for a
/// `w` rounded just past 1 (Grassia, "Practical parameterization of rotations using the exponential map",
/// *Journal of Graphics Tools* 3(3), 1998).
#[must_use]
pub fn rotation_vector(q: DQuat) -> DVec3 {
    let q = if q.w < 0.0 { -q } else { q };
    let v = DVec3::new(q.x, q.y, q.z);
    let s = v.length();
    if s < 1e-12 {
        return v * 2.0;
    }
    v * (2.0 * det::atan2(s, q.w) / s)
}

/// The signed angle, in (−π, π], that a rotation turns about `axis` (a unit vector): its twist, once the swing that tips
/// `axis` itself is taken off. For a rotation about `axis` alone, [`rotation_vector`] along it.
#[must_use]
pub fn angle_about(q: DQuat, axis: DVec3) -> f64 {
    let q = if q.w < 0.0 { -q } else { q };
    let along = DVec3::new(q.x, q.y, q.z).dot(axis);
    2.0 * det::atan2(along, q.w)
}
