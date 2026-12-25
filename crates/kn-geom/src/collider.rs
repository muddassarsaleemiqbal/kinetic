//! The collision geometry parry works on, made from a [`Shape`].

use kn_math::DVec3;
use parry3d_f64::math::Pose as PPose;
use parry3d_f64::shape::SharedShape;

use crate::Shape;

/// The collision shape for a body's shape.
#[must_use]
pub fn collider(shape: &Shape) -> SharedShape {
    let (turn, convex) = convex(shape);
    // A shape turned from parry's own axes is a compound of one part.
    if matches!(shape, Shape::Cylinder { .. } | Shape::Wedge { .. }) {
        SharedShape::compound(vec![(turn, convex)])
    } else {
        convex
    }
}

/// parry's convex shape for a [`Shape`] and its pose in the shape's axes.
pub(crate) fn convex(shape: &Shape) -> (PPose, SharedShape) {
    let straight = |s| (PPose::IDENTITY, s);
    match *shape {
        Shape::Box { half_extents } => straight(SharedShape::cuboid(half_extents.x, half_extents.y, half_extents.z)),
        Shape::Sphere { radius } => straight(SharedShape::ball(radius.value())),
        // A capsule of no length is a ball, and given as one: parry's capsule on a degenerate segment found contact
        // points that were not a number on a rod's end (issue #43).
        Shape::Capsule { half_length, radius } if half_length.value() <= 0.0 => {
            straight(SharedShape::ball(radius.value()))
        }
        Shape::Capsule { half_length, radius } => {
            let h = half_length.value();
            straight(SharedShape::capsule(DVec3::new(-h, 0.0, 0.0), DVec3::new(h, 0.0, 0.0), radius.value()))
        }
        Shape::RoundBox { radius, .. } => {
            let core = shape.core();
            straight(SharedShape::round_cuboid(core.x, core.y, core.z, radius.value()))
        }
        // The eight corners of the trapezoidal prism, about the middle of its height, then moved so that the body's
        // origin is its centre of mass. A knife-edged wedge gives two pairs of equal corners, which the hull drops.
        Shape::Wedge { half_extents: h, taper } => {
            let narrow = (h.x - taper.value()).max(0.0);
            let mut points = Vec::with_capacity(8);
            for &z in &[-h.z, h.z] {
                points.push(DVec3::new(-h.x, -h.y, z));
                points.push(DVec3::new(h.x, -h.y, z));
                points.push(DVec3::new(-narrow, h.y, z));
                points.push(DVec3::new(narrow, h.y, z));
            }
            let hull = SharedShape::convex_hull(&points).unwrap_or_else(|| {
                // A wedge of no size at all: a cuboid of the same bounds keeps the body solid rather than nothing.
                SharedShape::cuboid(h.x.max(1e-9), h.y.max(1e-9), h.z.max(1e-9))
            });
            (PPose::from_parts(DVec3::new(0.0, -shape.centroid_rise(), 0.0), kn_math::DQuat::IDENTITY), hull)
        }
        Shape::Cylinder { half_length, radius } => {
            // parry's cylinder stands along y; turned a quarter about z it lies along x.
            let turn = kn_math::DQuat::from_rotation_z(-core::f64::consts::FRAC_PI_2);
            (PPose::from_parts(DVec3::ZERO, turn), SharedShape::cylinder(half_length.value(), radius.value()))
        }
    }
}
