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
            Shape::Wedge { half_extents, taper } => wedge_inertia(rho, half_extents, taper.value()),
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

/// A trapezoidal prism's principal moments about its centre of mass, kg·m²: as wide as `2 h.x` at its `-y` face and
/// `2 taper` narrower at `+y`, `2 h.y` tall, `2 h.z` deep, of density `rho`.
///
/// The cross-section's own integrals, with its half width `a(y)` running from `a` at `-h` to `a − t` at `+h`, are the
/// area `A = 2h(2a − t)`, the first moment `My = −2h²t/3`, and the second moments `∫y² dA = 2h³(2a − t)/3` about the
/// middle of the height and `∫x² dA = h(a⁴ − (a−t)⁴)/(3t)` about the middle of the width (Beer & Johnston, *Vector
/// Mechanics for Engineers*, the composite-area method; the second is `4ha³/3` in the limit of no taper, which is a
/// rectangle's). Depth adds `A (2c)³ / 12` to the two moments across the prism, and the centre of mass sits
/// `My / A` along y, which the parallel-axis theorem then takes out.
fn wedge_inertia(rho: f64, h: kn_math::DVec3, taper: f64) -> [f64; 3] {
    let (a, t, c) = (h.x, taper.clamp(0.0, h.x), h.z);
    let area = 2.0 * h.y * (2.0 * a - t);
    let first = -2.0 * h.y * h.y * t / 3.0;
    let about_x = 2.0 * h.y * h.y * h.y * (2.0 * a - t) / 3.0;
    let thin = t <= 1e-12 * a.max(1.0);
    let about_y = if thin { 4.0 * h.y * a * a * a / 3.0 } else { h.y * (a * a * a * a - (a - t).powi(4)) / (3.0 * t) };
    let mass = rho * area * 2.0 * c;
    let depth = area * 8.0 * c * c * c / 12.0;
    let rise = if area <= 0.0 { 0.0 } else { first / area };
    let shift = mass * rise * rise;
    [
        rho * (2.0 * c * about_x + depth) - shift,
        rho * (2.0 * c * about_y + depth),
        rho * 2.0 * c * (about_x + about_y) - shift,
    ]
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

    /// A wedge of no taper is a box, and a wedge's weight and spin are what its cells add up to: the volume, the
    /// height of its centre of mass and `∫ x²` about that centre, counted cell by cell over a 90-cell grid for
    /// tapers from a tenth of its width to a knife edge. The cells are counted about the middle of the height and
    /// then moved to the centre of mass, which is how the closed form is written.
    #[test]
    fn a_wedge_weighs_what_its_cells_do_and_is_a_box_without_its_taper() {
        let h = DVec3::new(0.5, 0.3, 0.2);
        let (plain, box_) =
            (of(Shape::Wedge { half_extents: h, taper: Meters::new(0.0) }), of(Shape::Box { half_extents: h }));
        assert!((plain.0 / box_.0 - 1.0).abs() < 1e-12, "a wedge of no taper weighs {} against {}", plain.0, box_.0);
        assert!(
            plain.1.iter().zip(box_.1).all(|(x, y)| (x / y - 1.0).abs() < 1e-12),
            "a wedge of no taper spins as {:?} against {:?}",
            plain.1,
            box_.1
        );
        let n = 90;
        for taper in [0.05, 0.2, 0.35, 0.5] {
            let shape = Shape::Wedge { half_extents: h, taper: Meters::new(taper) };
            let rise = shape.centroid_rise();
            let (mut m, mut first, mut i) = (0.0, 0.0, [0.0; 3]);
            let mid = |k: u32, half: f64| (2.0 * (f64::from(k) + 0.5) / f64::from(n) - 1.0) * half;
            let cell = 8.0 * h.x * h.y * h.z / f64::from(n).powi(3) * Material::STEEL.density.value();
            for a in 0..n {
                for b in 0..n {
                    for c in 0..n {
                        let p = DVec3::new(mid(a, h.x), mid(b, h.y), mid(c, h.z));
                        let part = (p.y + h.y) / (2.0 * h.y);
                        if p.x.abs() > h.x - taper * part {
                            continue;
                        }
                        m += cell;
                        first += cell * p.y;
                        let q = DVec3::new(p.x, p.y - rise, p.z) * DVec3::new(p.x, p.y - rise, p.z);
                        for (sum, d) in i.iter_mut().zip([q.y + q.z, q.z + q.x, q.x + q.y]) {
                            *sum += cell * d;
                        }
                    }
                }
            }
            let (mass, inertia) = of(shape);
            assert!((mass / m - 1.0).abs() < 3e-3, "taper {taper}: {mass} against {m}");
            assert!((first / m - rise).abs() < 2e-3, "taper {taper}: its middle is at {} against {rise}", first / m);
            assert!(
                inertia.iter().zip(i).all(|(x, y)| (x / y - 1.0).abs() < 6e-3),
                "taper {taper}: {inertia:?} against {i:?}"
            );
        }
    }
}
