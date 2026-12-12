//! Two bodies' overlap and a point's distance outside a body, at given poses, whatever the bodies' collision filters:
//! for checking a scene as it is built (a machine's parts that never collide may still not overlap, and a joint's
//! anchor must be on both its parts' metal).

use kn_body::{BodyEntry, Pose};
use kn_math::DVec3;
use parry3d_f64::math::Pose as PPose;

/// A pose as parry's.
fn parry(p: Pose) -> PPose {
    PPose::from_parts(p.position, p.rotation)
}

/// How deep `a` at `pa` and `b` at `pb` overlap, m (0 if they do not). `None` if parry cannot say for the pair.
#[must_use]
pub fn overlap(a: &BodyEntry, pa: Pose, b: &BodyEntry, pb: Pose) -> Option<f64> {
    let found = parry3d_f64::query::contact(&parry(pa), a.collider.as_ref(), &parry(pb), b.collider.as_ref(), 0.0);
    match found {
        Ok(Some(c)) => Some(kn_math::det::max(-c.dist, 0.0)),
        Ok(None) => Some(0.0),
        Err(_) => None,
    }
}

/// How far the world point `point` lies outside `body` at `pose`, m (0 on or inside it).
#[must_use]
pub fn outside(body: &BodyEntry, pose: Pose, point: DVec3) -> f64 {
    body.collider.as_ref().distance_to_point(&parry(pose), point, true)
}
