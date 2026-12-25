//! Two bodies' overlap and a point's distance outside a body, at given poses, whatever the bodies' collision filters:
//! for checking a scene as it is built (a machine's parts that never collide may still not overlap, and a joint's
//! anchor must be on both its parts' metal).

use kn_body::{BodyEntry, Pose};
use kn_math::DVec3;
use parry3d_f64::math::Pose as PPose;
use parry3d_f64::query::{ClosestPoints, Ray, ShapeCastOptions, closest_points, intersection_test};
use parry3d_f64::shape::{Ball, Segment, SharedShape, Triangle};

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
    let half = body.shape.local_half_extents();
    let reach = half.length() + radius;
    let along = kn_math::det::clamp((pose.position - from).dot(way) / way.length_squared().max(1e-300), 0.0, 1.0);
    if (from + way * along - pose.position).length() > reach {
        return None;
    }
    // Or all of it beyond one side of the box about it: a floor under the hand that passes over it.
    let near = half + DVec3::splat(radius * (1.0 + 1e-9) + 1e-9);
    let into = |p: DVec3| pose.rotation.conjugate() * (p - pose.position);
    let (a, b) = (into(from), into(to));
    if a.min(b).cmpgt(near).any() || a.max(b).cmplt(-near).any() {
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

/// The part of a sweep the halving stops at: a tip's millimetre in the metre it moves in a step.
const FINE: f64 = 1.0 / 1024.0;

/// Where a straight rod, given by its two ends (world), first touches `body` at `pose` as it sweeps from lying at `from`
/// to lying at `to`: the share of the sweep done and the point. What it sweeps is taken as two flat triangles, so a rod
/// no thicker than a wire still meets one across its way. `None` if it passes clear.
#[must_use]
pub fn swept(body: &BodyEntry, pose: Pose, from: [DVec3; 2], to: [DVec3; 2]) -> Option<(f64, DVec3)> {
    let shape = body.collider.as_ref();
    let bounds = shape.compute_bounding_sphere(&parry(pose));
    let middle = (from[0] + from[1] + to[0] + to[1]) * 0.25;
    let reach =
        [from[0], from[1], to[0], to[1]].iter().fold(0.0, |most, p| kn_math::det::max(most, (*p - middle).length()));
    if (bounds.center() - middle).length() > bounds.radius() + reach {
        return None;
    }
    let at = |share: f64| (from[0].lerp(to[0], share), from[1].lerp(to[1], share));
    let touched = |start: f64, end: f64| {
        let ((a, b), (c, d)) = (at(start), at(end));
        [Triangle::new(a, b, d), Triangle::new(a, d, c)]
            .iter()
            .any(|t| intersection_test(&PPose::IDENTITY, t, &parry(pose), shape).is_ok_and(|hit| hit.intersecting))
    };
    if !touched(0.0, 1.0) {
        return None;
    }
    let (mut clear, mut width) = (0.0, 1.0);
    while width > FINE {
        width *= 0.5;
        if !touched(clear, clear + width) {
            clear += width;
        }
    }
    let (a, b) = at(clear);
    let point = match closest_points(&PPose::IDENTITY, &Segment::new(a, b), &parry(pose), shape, reach) {
        Ok(ClosestPoints::WithinMargin(on_rod, _)) => on_rod,
        // Lying in it already: where it goes in from its first end.
        _ => shape.cast_ray(&parry(pose), &Ray::new(a, b - a), 1.0, true).map_or(a, |share| a + (b - a) * share),
    };
    Some((clear, point))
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
