//! A tough member that nothing holds sideways: it tips over long before it yields (`damage-wear-structure.md` §3.2 item 2; [`Unbraced`]).
//!
//! **It tips at `M_b = χ_LT M_pl`** about its strong axis, and rolls. Rolled by `φ` its weak axis takes `M sin φ` of the moment, so that it comes to rest on that axis, yielding, at
//! `sin φ = M_pl,weak / M_b`: from there it turns about its rolled weak axis, aside more than down, at its weak plastic moment, as any hinge does. The roll is kept for good. The body the
//! member carries is not turned by it: over a member's length the roll is the member's own, its two ends held upright.
//!
//! **Which section.** Anything deeper than it is wide: I-beams, channels, hats and angles as well as flat bars, by [`Unbraced`]'s formula for a section alike on both sides of its strong axis (a hat's
//! and an angle's own lack of symmetry is left out). A round, a tube and a square never tip. Curves: a rolled I's a, or b deeper than twice its width; any other d (EN 1993-1-1 table 6.4).

use kn_math::{DQuat, DVec3, det};
use kn_units::{CubicMeters, Meters, MetersToFourth, MetersToSixth, Pascals, SquareMeters};

use super::Bent;
use crate::member::steel::over_shear;
use crate::profile::{Bending, Properties};
use crate::{Curve, JointLoad, Member, Section, Unbraced};

/// How far a member runs with nothing to hold it sideways.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Unheld {
    /// Between the places it is held upright.
    pub length: Meters,
    /// How the moment runs along it, `C₁` ([`Unbraced::shape`]).
    pub shape: f64,
}

impl Unheld {
    /// Out from a wall, a load at its far end: `M_cr = 4.013 √(E I G I_t) / L` for a narrow bar (Timoshenko and Gere, *Theory of Elastic Stability*, 2nd ed. 1961, ch. 6), 1.28 times an even moment's.
    /// On the safe side for one that also resists by warping.
    #[must_use]
    pub const fn cantilever(length: Meters) -> Self {
        Self { length, shape: 4.013 / core::f64::consts::PI }
    }
}

/// What a load does to a tough member ([`Bent::bends`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bends {
    /// The moment over what turns it on there: 1 or more turns it.
    pub past: f64,
    /// The axis it turns about, a unit vector in its own axes, the way it turns.
    pub axis: DVec3,
    /// How far it has rolled over then, rad.
    pub roll: f64,
}

/// A section's two plastic moments and what the strong one is cut to unheld, N·m, with its strong axis and its weak one.
struct Tips {
    whole: f64,
    over: f64,
    weak: f64,
    about: [DVec3; 2],
}

impl Section {
    /// Its properties about its own axes, and how far the direction it is deep along is turned from `y`, rad; none for a round one.
    pub(super) fn deep(&self) -> Option<(f64, Properties)> {
        if let Some(p) = self.profile() {
            return Some((0.0, p.properties()));
        }
        if let Some(o) = self.open() {
            let axis = |[i, e, p]: [f64; 3]| Bending {
                second_moment: MetersToFourth::new(i),
                elastic: CubicMeters::new(e),
                plastic: CubicMeters::new(p),
            };
            let properties = Properties {
                area: SquareMeters::new(o.area),
                major: axis(o.strong),
                minor: axis(o.weak),
                torsion: MetersToFourth::new(o.torsion),
                warping: MetersToSixth::new(o.warping),
            };
            return Some((o.turned, properties));
        }
        let Self::Rectangle { y, z } = *self else { return None };
        let axis = |i: MetersToFourth, w: f64, across: Meters| Bending {
            second_moment: i,
            elastic: CubicMeters::new(2.0 * i.value() / across.value()),
            plastic: CubicMeters::new(w),
        };
        let ([iy, iz], [wy, wz]) = (self.second_moments(), self.plastic_moduli());
        let (about_y, about_z) = (axis(iy, wy, z), axis(iz, wz, y));
        let (turned, major, minor) =
            if y >= z { (0.0, about_z, about_y) } else { (core::f64::consts::FRAC_PI_2, about_y, about_z) };
        let (area, torsion) = (self.area(), self.torsion_constant());
        Some((turned, Properties { area, major, minor, torsion, warping: MetersToSixth::new(0.0) }))
    }

    /// The curve it tips on.
    const fn tips_on(&self) -> Curve {
        match self {
            Self::I { depth, width, .. } if depth.value() <= 2.0 * width.value() => Curve::A,
            Self::I { .. } => Curve::B,
            _ => Curve::D,
        }
    }
}

impl Member {
    /// It as a beam over `free`, and how far the direction it is deep along is turned from `y`, rad; none for a round one.
    #[must_use]
    pub fn unbraced(&self, free: &Unheld) -> Option<(f64, Unbraced)> {
        let (turned, section) = self.section.deep()?;
        let modulus = self.material.youngs_modulus;
        let beam = Unbraced {
            section,
            modulus,
            shear_modulus: Pascals::new(modulus.value() / over_shear(&self.material)),
            yield_strength: self.material.yield_strength,
            length: free.length,
            shape: free.shape,
        };
        Some((turned, beam))
    }
}

impl Bent {
    /// `v` of the member's axes in those of its section, which has rolled.
    pub(super) fn rolled(&self, v: DVec3) -> DVec3 {
        if self.roll == 0.0 { v } else { DQuat::from_rotation_x(-self.roll) * v }
    }

    /// What tips `member` under the axial force `axial`, N; none for one held all along, or that cannot.
    fn tips(&self, member: &Member, axial: f64) -> Option<Tips> {
        let (turned, beam) = member.unbraced(self.unheld.as_ref()?)?;
        let share = beam.reduction(member.section.tips_on());
        let (sin, cos) = det::sin_cos(turned);
        let about = [DVec3::new(0.0, sin, -cos), DVec3::new(0.0, cos, sin)];
        let [whole, weak] =
            about.map(|axis| member.section.plastic_moment(axis, axial, member.material.yield_strength).value());
        (share < 1.0 && whole > 0.0 && weak > 0.0).then_some(Tips { whole, over: share * whole, weak, about })
    }

    /// What it takes about `axis`, one of its section's, before any hardening, N·m.
    pub(super) fn fresh(&self, member: &Member, axis: DVec3, axial: f64) -> f64 {
        let held = member.section.plastic_moment(axis, axial, member.material.yield_strength).value();
        match self.tips(member, axial) {
            Some(t) if held > 0.0 => {
                let [strong, _] = t.about;
                1.0 / (1.0 / held + axis.dot(strong).abs() * (1.0 / t.over - 1.0 / t.whole))
            }
            _ => held,
        }
    }

    /// What `load` does to it: how far past what turns it, about which axis, and how far over it rolls first. `None` with no bending.
    #[must_use]
    pub fn bends(&self, member: &Member, load: &JointLoad) -> Option<Bends> {
        let way = Self::turns_about(load)?;
        let (moment, axial) = (load.bending().value(), load.force.x);
        let past = |axis: DVec3, m: f64| {
            let hold = self.yields_at(member, axis, axial).value();
            if hold > 0.0 { m / hold } else { f64::INFINITY }
        };
        let plain = Bends { past: past(way, moment), axis: way, roll: self.roll };
        let Some(t) = self.tips(member, axial) else { return Some(plain) };
        let [strong, weak] = t.about;
        let parts = [strong, weak].map(|axis| self.rolled(way).dot(axis));
        let sign = |x: f64| if x < 0.0 { -1.0 } else { 1.0 };
        let [s, w] = parts;
        if self.roll == 0.0 {
            if s.abs() / t.over <= w.abs() / t.weak {
                return Some(plain);
            }
            // Over the way it already leans.
            let roll = -sign(s) * sign(w) * det::asin((t.weak / t.over).min(1.0));
            let axis = DQuat::from_rotation_x(roll) * weak * sign(w);
            return Some(Bends { axis, roll, ..plain });
        }
        // Rolled, each of its axes takes its own part.
        let turned = DQuat::from_rotation_x(self.roll);
        let of = |axis: DVec3, part: f64| {
            let axis = turned * axis * sign(part);
            Bends { past: past(axis, moment * part.abs()), axis, roll: self.roll }
        };
        let (deep, flat) = (of(strong, s), of(weak, w));
        Some(if flat.past >= deep.past { flat } else { deep })
    }
}

#[cfg(test)]
mod tests;
