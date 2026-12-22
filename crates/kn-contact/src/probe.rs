//! Two bodies' overlap and a point's distance outside a body, at given poses, whatever the bodies' collision filters:
//! for checking a scene as it is built (a machine's parts that never collide may still not overlap, and a joint's
//! anchor must be on both its parts' metal).

use kn_body::{BodyEntry, Pose};
use kn_math::DVec3;
use parry3d_f64::math::Pose as PPose;
use parry3d_f64::query::{Ray, ShapeCastOptions};
use parry3d_f64::shape::{Ball, SharedShape};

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

/// The share of the way from `from` to `to` (world) at which a ball of `radius` first touches `body` at `pose`: `None`
/// if it passes clear, or starts inside it.
#[must_use]
pub fn struck(body: &BodyEntry, pose: Pose, (from, to): (DVec3, DVec3), radius: f64) -> Option<f64> {
    let way = to - from;
    // Clear of the ball about the body whichever way it is turned: most of a scene's bodies.
    let reach = body.shape.local_half_extents().length() + radius;
    let along = kn_math::det::clamp((pose.position - from).dot(way) / way.length_squared().max(1e-300), 0.0, 1.0);
    if (from + way * along - pose.position).length() > reach {
        return None;
    }
    let shape = body.collider.as_ref();
    if shape.distance_to_point(&parry(pose), from, true) <= radius {
        return None;
    }
    if radius <= 0.0 {
        return shape.cast_ray(&parry(pose), &Ray::new(from, way), 1.0, true);
    }
    let options = ShapeCastOptions { max_time_of_impact: 1.0, ..ShapeCastOptions::default() };
    let ball = Ball::new(radius);
    let (at, still) = (parry(Pose::at(from)), DVec3::ZERO);
    parry3d_f64::query::cast_shapes(&at, way, &ball, &parry(pose), still, shape, options)
        .ok()
        .flatten()
        .map(|hit| hit.time_of_impact)
}

/// How far the world point `point` lies outside `body` at `pose`, m (0 on or inside it).
#[must_use]
pub fn outside(body: &BodyEntry, pose: Pose, point: DVec3) -> f64 {
    body.collider.as_ref().distance_to_point(&parry(pose), point, true)
}

/// A body's surface as it stands now, kept apart from its world: what a wheel or a track rolling onto it asks where it is.
#[derive(Clone)]
pub struct Face {
    collider: SharedShape,
    pose: Pose,
}

impl Face {
    /// `body`'s at `pose`.
    #[must_use]
    pub fn of(body: &BodyEntry, pose: Pose) -> Self {
        Self { collider: body.collider.clone(), pose }
    }

    /// Where the straight way from `from` to `to` (world) first meets it, and its outward normal there. `None` if the way
    /// passes it by or starts inside it.
    #[must_use]
    pub fn met(&self, from: DVec3, to: DVec3) -> Option<(DVec3, DVec3)> {
        let way = to - from;
        let hit = self.collider.cast_ray_and_get_normal(&parry(self.pose), &Ray::new(from, way), 1.0, true)?;
        (hit.time_of_impact > 0.0).then_some((from + way * hit.time_of_impact, hit.normal))
    }
}
