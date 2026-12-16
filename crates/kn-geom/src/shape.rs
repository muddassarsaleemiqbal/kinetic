//! A body's shape: what it collides with and what its mass and inertia are computed from.

use kn_math::DVec3;
use kn_units::{CubicMeters, Meters};

/// A body's collision and mass shape, centred on the body's origin.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Shape {
    /// A box with these half extents along its local x, y and z.
    Box {
        /// Half the size along each local axis, in metres.
        half_extents: DVec3,
    },
    /// A sphere.
    Sphere {
        /// Its radius.
        radius: Meters,
    },
    /// A capsule along its local x axis: a cylinder of `half_length` each side of the centre, capped by hemispheres.
    Capsule {
        /// Half the cylinder's length (not counting the caps).
        half_length: Meters,
        /// The radius of the cylinder and the caps.
        radius: Meters,
    },
    /// A solid cylinder along its local x axis: a disc, a shaft, a gear's blank.
    Cylinder {
        /// Half its length.
        half_length: Meters,
        /// Its radius.
        radius: Meters,
    },
}

impl Shape {
    /// A box from its full size along x, y and z.
    #[must_use]
    pub fn cuboid(size: DVec3) -> Self {
        Self::Box { half_extents: size * 0.5 }
    }

    /// The volume.
    #[must_use]
    pub fn volume(&self) -> CubicMeters {
        let pi = core::f64::consts::PI;
        CubicMeters::new(match *self {
            Self::Box { half_extents: h } => 8.0 * h.x * h.y * h.z,
            Self::Sphere { radius } => 4.0 / 3.0 * pi * radius.value() * radius.value() * radius.value(),
            Self::Capsule { half_length, radius } => {
                let (l, r) = (2.0 * half_length.value(), radius.value());
                pi * r * r * l + 4.0 / 3.0 * pi * r * r * r
            }
            Self::Cylinder { half_length, radius } => pi * radius.value() * radius.value() * 2.0 * half_length.value(),
        })
    }

    /// The half extents of the box that bounds the shape in its own axes.
    #[must_use]
    pub fn local_half_extents(&self) -> DVec3 {
        match *self {
            Self::Box { half_extents } => half_extents,
            Self::Sphere { radius } => DVec3::splat(radius.value()),
            Self::Capsule { half_length, radius } => {
                DVec3::new(half_length.value() + radius.value(), radius.value(), radius.value())
            }
            Self::Cylinder { half_length, radius } => DVec3::new(half_length.value(), radius.value(), radius.value()),
        }
    }
}
