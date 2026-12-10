//! The mass and inertia that follow from a shape and its material.
//!
//! Inertia tensors of homogeneous solids from Meriam & Kraige, *Engineering Mechanics: Dynamics*, appendix D
//! (box, sphere, solid cylinder); the capsule is a cylinder plus two hemispheres with the parallel-axis theorem
//! (Meriam & Kraige, section 7/8).

use kn_geom::Shape;
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms};

use crate::Material;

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

impl MassProperties {
    /// Mass and inertia of `shape` made solid from `material`.
    #[must_use]
    pub fn of(shape: &Shape, material: &Material) -> Self {
        let rho = material.density.value();
        let volume = shape.volume();
        let m = rho * volume.value();
        let i = match *shape {
            Shape::Box { half_extents: h } => {
                let (x, y, z) = (4.0 * h.x * h.x, 4.0 * h.y * h.y, 4.0 * h.z * h.z);
                [m * (y + z) / 12.0, m * (x + z) / 12.0, m * (x + y) / 12.0]
            }
            Shape::Sphere { radius } => {
                let v = 0.4 * m * radius.value() * radius.value();
                [v, v, v]
            }
            Shape::Capsule { half_length, radius } => capsule_inertia(rho, half_length.value(), radius.value()),
            Shape::Cylinder { half_length, radius } => {
                let (l, r) = (2.0 * half_length.value(), radius.value());
                let transverse = m * (3.0 * r * r + l * l) / 12.0;
                [0.5 * m * r * r, transverse, transverse]
            }
        };
        Self { mass: Kilograms::new(m), inertia: i.map(KilogramMetersSquared::new), volume }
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
