//! The collision geometry parry works on, made from a [`Shape`].

use kn_math::DVec3;
use parry3d_f64::math::Pose as PPose;
use parry3d_f64::shape::SharedShape;

use crate::Shape;

/// The collision shape for a body's shape.
#[must_use]
pub fn collider(shape: &Shape) -> SharedShape {
    match *shape {
        Shape::Box { half_extents } => SharedShape::cuboid(half_extents.x, half_extents.y, half_extents.z),
        Shape::Sphere { radius } => SharedShape::ball(radius.value()),
        // A capsule of no length is a ball, and given as one: parry's capsule on a degenerate segment found contact
        // points that were not a number on a rod's end (issue #43).
        Shape::Capsule { half_length, radius } if half_length.value() <= 0.0 => SharedShape::ball(radius.value()),
        Shape::Capsule { half_length, radius } => {
            let h = half_length.value();
            SharedShape::capsule(DVec3::new(-h, 0.0, 0.0), DVec3::new(h, 0.0, 0.0), radius.value())
        }
        Shape::Cylinder { half_length, radius } => {
            // parry's cylinder stands along y; turned a quarter about z it lies along x.
            let turn = kn_math::DQuat::from_rotation_z(-core::f64::consts::FRAC_PI_2);
            let cylinder = SharedShape::cylinder(half_length.value(), radius.value());
            SharedShape::compound(vec![(PPose::from_parts(DVec3::ZERO, turn), cylinder)])
        }
    }
}
