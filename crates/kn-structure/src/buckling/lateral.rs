//! A beam that tips sideways (`damage-wear-structure.md` §3.2 item 2): bent about its strong axis with nothing holding its
//! pressed flange, a deep narrow beam bows out sideways and rolls over long before it yields.
//!
//! **When.** The elastic critical moment of a doubly symmetric section over an unheld length `L`, its ends held upright
//! (Timoshenko and Gere, *Theory of Elastic Stability*, 2nd ed. 1961, ch. 6):
//! `M_cr = C₁ (π² E I_z / L²) √(I_w / I_z + L² G I_t / (π² E I_z))`, with `C₁` 1 under an even moment, 1.13 under an even
//! load and 1.35 under one at the middle. A closed box or a tube twists so stiffly that its own length never brings it near.
//!
//! **What a real one carries.** `M_b = χ_LT W_pl f_y`, `χ_LT` the column's reduction on the slenderness `√(W_pl f_y / M_cr)`
//! (EN 1993-1-1 §6.3.2.2, the general case), a rolled I on curve a up to twice as deep as wide and on b past it, a welded
//! one on c and d (table 6.4).
//!
//! **After.** Rolled by `φ` it is bent about its weak axis by `M sin φ`, and turns there once that reaches `W_pl,z f_y`: it
//! carries no more than that over `sin φ`.

use core::f64::consts::PI;

use kn_math::det;
use kn_units::{Meters, NewtonMeters, Pascals, Radians};

use super::Curve;
use crate::profile::Properties;

/// A beam of one profile over a length nothing holds sideways.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Unbraced {
    /// Its section, bent about its major axis.
    pub section: Properties,
    /// Young's modulus.
    pub modulus: Pascals,
    /// The shear modulus.
    pub shear_modulus: Pascals,
    /// Yield strength.
    pub yield_strength: Pascals,
    /// Between the places it is held sideways, `L`.
    pub length: Meters,
    /// How the moment runs along it, `C₁`.
    pub shape: f64,
}

impl Unbraced {
    /// The elastic critical moment `M_cr`.
    #[must_use]
    pub fn critical(&self) -> NewtonMeters {
        let s = &self.section;
        let side = self.modulus.value() * s.minor.second_moment.value();
        let l = self.length.value();
        if side <= 0.0 || l <= 0.0 {
            return NewtonMeters::new(if side <= 0.0 { 0.0 } else { f64::INFINITY });
        }
        let euler = PI * PI * side / (l * l);
        let warps = s.warping.value() / s.minor.second_moment.value();
        let twists = self.shear_modulus.value() * s.torsion.value() / euler;
        NewtonMeters::new(self.shape * euler * det::sqrt(warps + twists))
    }

    /// The whole section's yield about its major axis, `W_pl f_y`: what it carries held sideways.
    #[must_use]
    pub fn plastic(&self) -> NewtonMeters {
        NewtonMeters::new(self.section.major.plastic.value() * self.yield_strength.value())
    }

    /// The share `χ_LT` of its plastic moment it carries unheld, on `curve`. A section bent about the axis it is weaker
    /// or as weak on cannot tip, and carries it whole.
    #[must_use]
    pub fn reduction(&self, curve: Curve) -> f64 {
        if self.section.major.second_moment.value() <= self.section.minor.second_moment.value() {
            return 1.0;
        }
        curve.reduction(self.plastic().value(), self.critical().value())
    }

    /// The moment it tips over at, `χ_LT W_pl f_y`.
    #[must_use]
    pub fn resistance(&self, curve: Curve) -> NewtonMeters {
        NewtonMeters::new(self.reduction(curve) * self.plastic().value())
    }

    /// What it carries once it has rolled over by `roll`, never more than the moment it tipped at.
    #[must_use]
    pub fn after_tipping(&self, roll: Radians, tipped_at: NewtonMeters) -> NewtonMeters {
        let weak = self.section.minor.plastic.value() * self.yield_strength.value();
        let lean = det::sin(roll.value().abs().min(PI / 2.0));
        NewtonMeters::new(if lean > 0.0 { det::min(weak / lean, tipped_at.value()) } else { tipped_at.value() })
    }
}
