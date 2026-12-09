//! Shapes, and the mass and inertia that follow from a shape and its material.
//!
//! Inertia tensors of homogeneous solids from Meriam & Kraige, *Engineering Mechanics: Dynamics*, appendix D
//! (box, sphere, solid cylinder); the capsule is a cylinder plus two hemispheres with the parallel-axis theorem
//! (Meriam & Kraige, section 7/8).

use kn_math::DVec3;
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms, Meters};

use crate::Material;

/// A body's collision and mass shape, centred on the body's origin.
#[derive(Clone, Copy, Debug, PartialEq)]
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

/// Mass, central inertia (principal, in the body's axes) and volume.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MassProperties {
    /// The mass.
    pub mass: Kilograms,
    /// The principal moments of inertia about the centre of mass, along the body's local x, y and z.
    pub inertia: [KilogramMetersSquared; 3],
    /// The volume.
    pub volume: CubicMeters,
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

    /// Mass and inertia of the shape made solid from `material`.
    #[must_use]
    pub fn mass_properties(&self, material: &Material) -> MassProperties {
        let rho = material.density.value();
        let volume = self.volume();
        let m = rho * volume.value();
        let i = match *self {
            Self::Box { half_extents: h } => {
                let (x, y, z) = (4.0 * h.x * h.x, 4.0 * h.y * h.y, 4.0 * h.z * h.z);
                [m * (y + z) / 12.0, m * (x + z) / 12.0, m * (x + y) / 12.0]
            }
            Self::Sphere { radius } => {
                let v = 0.4 * m * radius.value() * radius.value();
                [v, v, v]
            }
            Self::Capsule { half_length, radius } => capsule_inertia(rho, half_length.value(), radius.value()),
            Self::Cylinder { half_length, radius } => {
                let (l, r) = (2.0 * half_length.value(), radius.value());
                let transverse = m * (3.0 * r * r + l * l) / 12.0;
                [0.5 * m * r * r, transverse, transverse]
            }
        };
        MassProperties { mass: Kilograms::new(m), inertia: i.map(KilogramMetersSquared::new), volume }
    }

    /// The half extents of the box that bounds the shape in its own axes.
    pub(crate) fn local_half_extents(&self) -> DVec3 {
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

/// A capsule along x: a solid cylinder of length `2h` and two hemispheres of radius `r`.
fn capsule_inertia(rho: f64, h: f64, r: f64) -> [f64; 3] {
    let pi = core::f64::consts::PI;
    let l = 2.0 * h;
    let mc = rho * pi * r * r * l;
    let ms = rho * 4.0 / 3.0 * pi * r * r * r;
    let axial = 0.5 * mc * r * r + 0.4 * ms * r * r;
    // A hemisphere's centroid is 3r/8 from its flat face; its central transverse moment is (83/320) m r², here for
    // both halves together (Meriam & Kraige, appendix D), moved out to h + 3r/8 by the parallel-axis theorem.
    let d = h + 3.0 * r / 8.0;
    let transverse = mc * (3.0 * r * r + l * l) / 12.0 + ms * (83.0 / 320.0 * r * r + d * d);
    [axial, transverse, transverse]
}
