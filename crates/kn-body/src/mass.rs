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
            Shape::RoundBox { radius, .. } => round_box_inertia(rho, shape.core(), radius.value()),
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

/// A box of half extents `c` grown by `r` all round: the box, a slab on each face, a quarter cylinder along each edge and
/// an eighth of a ball at each corner. `∫ x²` over each piece, the pieces on the two sides together: a slab's or an
/// edge's along x is `c.x² / 3` of its volume; past the box, `∫ (c + u)² = V c² + 2 c ∫u + ∫u²` with `∫|u|` and `∫u²` over a
/// disc `4 r³ / 3` and `π r⁴ / 4`, over a ball `π r⁴ / 2` and `4 π r⁵ / 15`.
fn round_box_inertia(rho: f64, c: kn_math::DVec3, r: f64) -> [f64; 3] {
    let pi = core::f64::consts::PI;
    let (r2, r3) = (r * r, r * r * r);
    let square = |a: f64, b: f64, c: f64| {
        let along = (8.0 * a * b * c + 8.0 * a * (b + c) * r + 2.0 * pi * r2 * a) * a * a / 3.0;
        let out = a + r;
        let slabs = 8.0 * b * c * (out * out * out - a * a * a) / 3.0;
        let edges = 2.0 * (b + c) * (pi * r2 * a * a + 8.0 / 3.0 * a * r3 + pi * r2 * r2 / 4.0);
        let corners = 4.0 / 3.0 * pi * r3 * a * a + pi * a * r2 * r2 + 4.0 / 15.0 * pi * r2 * r3;
        along + slabs + edges + corners
    };
    let (x, y, z) = (square(c.x, c.y, c.z), square(c.y, c.z, c.x), square(c.z, c.x, c.y));
    [rho * (y + z), rho * (z + x), rho * (x + y)]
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

#[cfg(test)]
mod tests {
    use kn_math::DVec3;
    use kn_units::Meters;

    use super::*;

    fn of(shape: Shape) -> (f64, [f64; 3]) {
        let m = MassProperties::of(&shape, &Material::STEEL);
        (m.mass.value(), m.inertia.map(KilogramMetersSquared::value))
    }

    /// A round box is a box with no radius, a ball with nothing inside, and a capsule with a line inside, to rounding.
    #[test]
    fn a_round_box_runs_from_a_box_to_a_ball_and_a_capsule() {
        let r = Meters::new(0.2);
        let round = |size: DVec3, radius: Meters| Shape::RoundBox { half_extents: size, radius };
        let h = DVec3::new(0.5, 0.3, 0.2);
        let pairs = [
            (round(h, Meters::new(0.0)), Shape::Box { half_extents: h }),
            (round(DVec3::splat(0.2), r), Shape::Sphere { radius: r }),
            (round(DVec3::new(0.7, 0.2, 0.2), r), Shape::Capsule { half_length: Meters::new(0.5), radius: r }),
        ];
        for (a, b) in pairs {
            let ((ma, ia), (mb, ib)) = (of(a), of(b));
            assert!((ma / mb - 1.0).abs() < 1e-12, "{a:?}: {ma} against {mb}");
            assert!(ia.iter().zip(ib).all(|(x, y)| (x / y - 1.0).abs() < 1e-12), "{a:?}: {ia:?} against {ib:?}");
        }
    }

    /// And in between it is what its pieces add up to: the volume and `∫ x²` counted cell by cell.
    #[test]
    fn a_round_box_weighs_what_its_cells_do() {
        let (h, r) = (DVec3::new(0.5, 0.3, 0.2), 0.12);
        let shape = Shape::RoundBox { half_extents: h, radius: Meters::new(r) };
        let n = 60;
        let (mut m, mut i) = (0.0, [0.0; 3]);
        let mid = |k: u32, half: f64| (f64::from(k) + 0.5) / f64::from(n) * half;
        let cell = 8.0 * h.x * h.y * h.z / f64::from(n).powi(3) * Material::STEEL.density.value();
        for a in 0..n {
            for b in 0..n {
                for c in 0..n {
                    let p = DVec3::new(mid(a, h.x), mid(b, h.y), mid(c, h.z));
                    if (p - shape.core()).max(DVec3::ZERO).length() <= r {
                        let q = p * p;
                        m += cell;
                        for (sum, d) in i.iter_mut().zip([q.y + q.z, q.z + q.x, q.x + q.y]) {
                            *sum += cell * d;
                        }
                    }
                }
            }
        }
        let (mass, inertia) = of(shape);
        assert!((mass / m - 1.0).abs() < 2e-3, "{mass} against {m}");
        assert!(inertia.iter().zip(i).all(|(x, y)| (x / y - 1.0).abs() < 4e-3), "{inertia:?} against {i:?}");
    }
}
