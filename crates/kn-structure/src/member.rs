//! Structural members: section properties, and the stresses in a member from the joint load the solver computed.
//!
//! The load is the force and moment the joint transmits into the child body (from the articulated-body algorithm
//! or the constraint solver's own impulses; nothing re-derives it from accelerations). Stresses follow elementary
//! beam theory (Gere & Goodno, *Mechanics of Materials*, 8th ed.): axial `σ = N/A` (ch. 1), bending `σ = M c / I`
//! (eq. 5-13), torsion of circular sections `τ = T r / J` (eq. 3-13) and of rectangles after Roark's *Formulas for
//! Stress and Strain*, 7th ed., table 10.7 case 4. They are combined at the outer fibre by von Mises' criterion,
//! `σ_vm = √(σ² + 3τ²)` (Gere & Goodno, section 7.4). I-beams and boxes are in [`steel`].

use kn_math::DVec3;
use kn_units::{Meters, MetersToFourth, NewtonMeters, Newtons, Pascals, SquareMeters};

use kn_body::Material;

pub(crate) mod folded;
pub(crate) mod steel;

/// A member's cross-section, normal to its long (local x) axis.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Section {
    /// A solid rectangle, sized along the joint frame's local y and z (for a beam whose frame is the world's,
    /// `y` is its depth and `z` its width).
    Rectangle {
        /// Size along local y.
        y: Meters,
        /// Size along local z.
        z: Meters,
    },
    /// A solid round bar.
    Round {
        /// Its diameter.
        diameter: Meters,
    },
    /// A round tube.
    Tube {
        /// Its outside diameter.
        outer_diameter: Meters,
        /// Its wall thickness.
        wall: Meters,
    },
    /// An I-beam: its web along local y, its flanges along z, so it is strong bent about z ([`Section::profile`]).
    I {
        /// Its depth over its flanges.
        depth: Meters,
        /// Its flanges' width.
        width: Meters,
        /// Its web's thickness.
        web: Meters,
        /// Its flanges'.
        flange: Meters,
    },
    /// A rectangular hollow section.
    Box {
        /// Size along local y.
        height: Meters,
        /// Size along local z.
        width: Meters,
        /// Its wall thickness.
        wall: Meters,
    },
    /// A channel: its web along local y, its flanges both to `+z` of it, so it is strong bent about z. The joint holds it at its centroid, and a push across it that does not pass
    /// through its shear centre, behind its web, twists it (`thin.rs`).
    Channel {
        /// Its depth over its flanges.
        depth: Meters,
        /// Its flanges' width over its web.
        width: Meters,
        /// Its web's thickness.
        web: Meters,
        /// Its flanges'.
        flange: Meters,
    },
    /// An angle, its corner at the least of both: one leg along `+y`, the other along `+z`.
    Angle {
        /// Its leg along local y, over its corner.
        high: Meters,
        /// Its leg along local z.
        wide: Meters,
        /// Its thickness.
        wall: Meters,
    },
    /// A hat pressed from sheet, open below: its crown at `+y` between two walls, a lip out to either side at their feet.
    Hat {
        /// Its depth along local y.
        depth: Meters,
        /// Its crown's width over its walls.
        crown: Meters,
        /// Each lip's width beside them.
        lip: Meters,
        /// Its sheet's thickness.
        wall: Meters,
    },
}

/// The structural member a joint holds: the section and material of the part that carries the joint's load into
/// the child body. With one, the joint reports stresses and breaks at the material's ultimate strength.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Member {
    /// The cross-section at the joint, normal to the joint frame's x axis.
    pub section: Section,
    /// What it is made of.
    pub material: Material,
}

/// The forces and moments a joint transmits into its child body, in the joint frame at the anchor: what the member's near side gives its far side. With `x` running from the
/// parent to the child, a child that is pulled off is held back with a force along `−x`.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct JointLoad {
    /// Force along the joint frame's x, y and z, in newtons (x is axial for a member, a push positive: [`JointLoad::axial`]).
    pub force: DVec3,
    /// Moment about the joint frame's x, y and z at the anchor, in newton metres (x is torsion for a member).
    pub moment: DVec3,
}

impl JointLoad {
    /// The axial force (positive is tension).
    #[must_use]
    pub fn axial(&self) -> Newtons {
        Newtons::new(-self.force.x)
    }

    /// The transverse (shear) force's magnitude.
    #[must_use]
    pub fn shear(&self) -> Newtons {
        Newtons::new(kn_math::det::hypot(self.force.y, self.force.z))
    }

    /// The twisting moment about the member's axis.
    #[must_use]
    pub fn torsion(&self) -> NewtonMeters {
        NewtonMeters::new(self.moment.x)
    }

    /// The bending moment's magnitude.
    #[must_use]
    pub fn bending(&self) -> NewtonMeters {
        NewtonMeters::new(kn_math::det::hypot(self.moment.y, self.moment.z))
    }
}

/// The stresses at a member's critical section.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Stress {
    /// Axial stress, `N / A` (positive is tension).
    pub axial: Pascals,
    /// The largest bending stress at the outer fibre.
    pub bending: Pascals,
    /// The largest shear stress from torsion.
    pub torsion: Pascals,
    /// The largest transverse shear stress (at the neutral axis).
    pub shear: Pascals,
    /// The governing von Mises equivalent stress.
    pub von_mises: Pascals,
    /// `von_mises` over the material's ultimate strength, or a brittle material's greatest principal stress over what it bears of it: 1 or more
    /// breaks the member.
    pub utilisation: f64,
    /// Whether `von_mises` passes the yield strength.
    pub yielded: bool,
}

/// How much of its strength a brittle member uses, by Rankine's rule: its greatest principal tension over what pulls it apart, or its greatest
/// principal pressure over what crushes it; `None` for a material that yields. `axial` and `bending` are the stresses along it, `outer` the shear
/// at its outer fibre and `middle` at its middle.
pub(crate) fn rankine(material: &Material, (axial, bending): (f64, f64), (outer, middle): (f64, f64)) -> Option<f64> {
    let crushes = material.crushes?.value();
    let principal = |sigma: f64, tau: f64| 0.5 * sigma + kn_math::det::sqrt(0.25 * sigma * sigma + tau * tau);
    let pulled = principal(axial + bending, outer).max(principal(axial, middle));
    let pressed = principal(bending - axial, outer).max(principal(-axial, middle));
    Some((pulled / material.ultimate_strength.value()).max(pressed / crushes).max(0.0))
}

impl Section {
    /// The area.
    #[must_use]
    pub fn area(&self) -> SquareMeters {
        let pi = core::f64::consts::PI;
        SquareMeters::new(match *self {
            Self::Rectangle { y, z } => y.value() * z.value(),
            Self::Round { diameter } => pi * diameter.value() * diameter.value() / 4.0,
            Self::Tube { outer_diameter, wall } => {
                let (d, di) = (outer_diameter.value(), (outer_diameter - wall * 2.0).value().max(0.0));
                pi * (d * d - di * di) / 4.0
            }
            Self::I { .. } | Self::Box { .. } => self.profile().map_or(0.0, |p| p.properties().area.value()),
            Self::Channel { .. } | Self::Angle { .. } | Self::Hat { .. } => self.open().map_or(0.0, |o| o.area),
        })
    }

    /// The second moments of area about local y and z (Gere & Goodno, appendix E).
    #[must_use]
    pub fn second_moments(&self) -> [MetersToFourth; 2] {
        let pi = core::f64::consts::PI;
        let [iy, iz] = match *self {
            // I_y = (size along y)(size along z)³ / 12 bends about y; I_z likewise about z.
            Self::Rectangle { y, z } => {
                let (b, h) = (y.value(), z.value());
                [b * h * h * h / 12.0, h * b * b * b / 12.0]
            }
            Self::Round { diameter } => {
                let d = diameter.value();
                let i = pi * d * d * d * d / 64.0;
                [i, i]
            }
            Self::Tube { outer_diameter, wall } => {
                let (d, di) = (outer_diameter.value(), (outer_diameter - wall * 2.0).value().max(0.0));
                let i = pi * (d * d * d * d - di * di * di * di) / 64.0;
                [i, i]
            }
            Self::I { .. } | Self::Box { .. } => self.profile().map_or([0.0; 2], |p| {
                let p = p.properties();
                [p.minor.second_moment.value(), p.major.second_moment.value()]
            }),
            Self::Channel { .. } | Self::Angle { .. } | Self::Hat { .. } => self.open().map_or([0.0; 2], |o| o.about),
        };
        [MetersToFourth::new(iy), MetersToFourth::new(iz)]
    }

    /// The torsion constant `J`, with which a length `L` twists by `T L / (G J)`: the polar moment for round
    /// sections; for a rectangle of long side `a` and short side `b`, `a b³ (1/3 − 0.21 (b/a)(1 − b⁴ / (12 a⁴)))`
    /// (Roark's *Formulas for Stress and Strain*, 7th ed., table 10.7 case 4, with its half-sides doubled).
    #[must_use]
    pub fn torsion_constant(&self) -> MetersToFourth {
        let [iy, iz] = self.second_moments().map(MetersToFourth::value);
        MetersToFourth::new(match *self {
            Self::Rectangle { y, z } => {
                let (long, short) = (y.value().max(z.value()), y.value().min(z.value()));
                if long <= 0.0 {
                    return MetersToFourth::new(0.0);
                }
                let ratio = short / long;
                long * short * short * short * (1.0 / 3.0 - 0.21 * ratio * (1.0 - ratio * ratio * ratio * ratio / 12.0))
            }
            Self::Round { .. } | Self::Tube { .. } => iy + iz,
            Self::I { .. } | Self::Box { .. } => self.profile().map_or(0.0, |p| p.properties().torsion.value()),
            Self::Channel { .. } | Self::Angle { .. } | Self::Hat { .. } => self.open().map_or(0.0, |o| o.torsion),
        })
    }

    /// The stresses from a joint load, judged against `material`.
    #[must_use]
    pub fn stress(&self, load: &JointLoad, material: &Material) -> Stress {
        if let Some(p) = self.profile() {
            return steel::stress(&p, &p.properties(), load, material);
        }
        if let Some(o) = self.open() {
            return folded::stress(&o, load, material);
        }
        let area = self.area().value();
        let [iy, iz] = self.second_moments().map(MetersToFourth::value);
        let axial = load.axial().value() / area;
        let (my, mz, t) = (load.moment.y.abs(), load.moment.z.abs(), load.moment.x.abs());
        let shear_force = kn_math::det::hypot(load.force.y, load.force.z);
        let (bending, torsion, shear) = match *self {
            Self::Rectangle { y, z } => {
                let (b, h) = (y.value(), z.value());
                // The worst corner carries both bending stresses (Gere & Goodno, section 6.4).
                let bending = my * (h / 2.0) / iy + mz * (b / 2.0) / iz;
                let (long, short) = (b.max(h), b.min(h));
                // Roark, table 10.7 case 4: τ_max = T (3a + 1.8b) / (a² b²) with a, b the long and short sides.
                let torsion = t * (3.0 * long + 1.8 * short) / (long * long * short * short);
                (bending, torsion, 1.5 * shear_force / area)
            }
            Self::Round { diameter } => {
                let r = diameter.value() / 2.0;
                (kn_math::det::hypot(my, mz) * r / iy, t * r / (iy + iz), 4.0 / 3.0 * shear_force / area)
            }
            Self::Tube { outer_diameter, .. } => {
                let r = outer_diameter.value() / 2.0;
                (kn_math::det::hypot(my, mz) * r / iy, t * r / (iy + iz), 2.0 * shear_force / area)
            }
            _ => (0.0, 0.0, 0.0),
        };
        let normal = axial.abs() + bending;
        let brittle = rankine(material, (axial, bending), (torsion, shear + torsion));
        let fibre = (normal * normal + 3.0 * torsion * torsion).sqrt();
        let web = 3.0_f64.sqrt() * (shear + torsion);
        let von_mises = fibre.max(web);
        Stress {
            axial: Pascals::new(axial),
            bending: Pascals::new(bending),
            torsion: Pascals::new(torsion),
            shear: Pascals::new(shear),
            von_mises: Pascals::new(von_mises),
            utilisation: brittle.unwrap_or(von_mises / material.ultimate_strength.value()),
            yielded: brittle.is_none() && von_mises > material.yield_strength.value(),
        }
    }
}
