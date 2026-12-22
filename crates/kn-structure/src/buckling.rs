//! A column's buckling (`damage-wear-structure.md` §3.3; plan 1.25): Euler's critical load for slender columns,
//! Johnson's parabola below the transition slenderness (Johnson, *The Theory and Practice of Modern Framed
//! Structures*, 1910; Gere and Goodno, *Mechanics of Materials*, 8th ed., §11.9), and EN 1993-1-1 §6.3.1's reduction
//! factor on the five buckling curves, which the strength checks use. A column past its buckle carries less: its
//! kinked middle is a plastic hinge, and `P δ = M_p` falls as it bows (the collapse mechanism of Horne, *Plastic
//! Theory of Structures*, 1971, ch. 7).
//!
//! Beside it: a beam that tips sideways under its bending ([`Unbraced`]) and thin walls that ripple
//! ([`effective_width`], [`crate::Profile::pressed`]).

mod lateral;
mod local;

pub use lateral::Unbraced;
pub use local::{Held, effective_width};

mod stepped;

use core::f64::consts::PI;

use kn_math::det;
use kn_units::{Meters, NewtonMeters, Newtons, Pascals};

use crate::profile::Properties;

pub use stepped::Stepped;

/// EN 1993-1-1 table 6.1's imperfection factors for the buckling curves a0, a, b, c and d.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Curve {
    /// a0: 0.13.
    A0,
    /// a: 0.21 (hot-finished hollow sections in S355).
    A,
    /// b: 0.34 (cold-formed hollow sections; rolled I about y).
    B,
    /// c: 0.49 (rolled I about z).
    C,
    /// d: 0.76.
    D,
}

impl Curve {
    /// Its imperfection factor `α`.
    #[must_use]
    pub const fn alpha(self) -> f64 {
        match self {
            Self::A0 => 0.13,
            Self::A => 0.21,
            Self::B => 0.34,
            Self::C => 0.49,
            Self::D => 0.76,
        }
    }

    /// The reduction factor `χ` of a part that would yield whole at `whole` and buckle elastically at `critical`:
    /// `λ̄ = √(whole / critical)`, `φ = ½ (1 + α (λ̄ − 0.2) + λ̄²)`, `χ = 1 / (φ + √(φ² − λ̄²))`, at most 1.
    #[must_use]
    pub fn reduction(self, whole: f64, critical: f64) -> f64 {
        if critical <= 0.0 {
            return 0.0;
        }
        let bar = det::sqrt(whole / critical);
        let phi = 0.5 * (1.0 + self.alpha() * (bar - 0.2) + bar * bar);
        det::min(1.0 / (phi + det::sqrt(det::max(phi * phi - bar * bar, 0.0))), 1.0)
    }
}

/// EN 1993-1-1 §6.3.1.2's `χ` for a column of squash load `squash` and critical load `critical`.
fn reduction(squash: f64, critical: f64, curve: Curve) -> f64 {
    if critical <= 0.0 {
        return 0.0;
    }
    let bar = det::sqrt(squash / critical);
    let phi = 0.5 * (1.0 + curve.alpha() * (bar - 0.2) + bar * bar);
    det::min(1.0 / (phi + det::sqrt(det::max(phi * phi - bar * bar, 0.0))), 1.0)
}

/// A pin-ended (or `K`-factored) column of one profile and steel.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Column {
    /// Its section, bending about its weaker axis.
    pub section: Properties,
    /// Young's modulus.
    pub modulus: Pascals,
    /// Yield strength.
    pub yield_strength: Pascals,
    /// Its effective length, `K L`.
    pub length: Meters,
}

impl Column {
    /// The radius of gyration about the weaker axis.
    fn radius(&self) -> f64 {
        let (a, i) = (self.section.area.value(), self.weak_inertia());
        if a > 0.0 { det::sqrt(i / a) } else { 0.0 }
    }

    /// The weaker axis' second moment.
    fn weak_inertia(&self) -> f64 {
        det::min(self.section.major.second_moment.value(), self.section.minor.second_moment.value())
    }

    /// Its slenderness `K L / r`.
    #[must_use]
    pub fn slenderness(&self) -> f64 {
        let r = self.radius();
        if r > 0.0 { self.length.value() / r } else { f64::INFINITY }
    }

    /// The slenderness where Johnson's parabola meets Euler's curve, `√(2π² E / f_y)`.
    #[must_use]
    pub fn transition(&self) -> f64 {
        det::sqrt(2.0 * PI * PI * self.modulus.value() / self.yield_strength.value())
    }

    /// Euler's critical load, `π² E I / (K L)²`.
    #[must_use]
    pub fn euler(&self) -> Newtons {
        let l = self.length.value();
        Newtons::new(if l > 0.0 {
            PI * PI * self.modulus.value() * self.weak_inertia() / (l * l)
        } else {
            f64::INFINITY
        })
    }

    /// The critical load: Euler's above the transition slenderness, Johnson's `A (f_y − (f_y / 2π)² (KL/r)² / E)`
    /// below it.
    #[must_use]
    pub fn critical(&self) -> Newtons {
        let (lambda, fy, e) = (self.slenderness(), self.yield_strength.value(), self.modulus.value());
        if lambda >= self.transition() {
            return self.euler();
        }
        let scale = fy / (2.0 * PI);
        Newtons::new(self.section.area.value() * (fy - scale * scale * lambda * lambda / e))
    }

    /// EN 1993-1-1 §6.3.1.2's reduction factor `χ` on `curve`: `φ = ½ (1 + α (λ̄ − 0.2) + λ̄²)`, `χ = 1 / (φ +
    /// √(φ² − λ̄²))`, at most 1, with `λ̄ = √(A f_y / N_cr)`.
    #[must_use]
    pub fn reduction(&self, curve: Curve) -> f64 {
        reduction(self.section.area.value() * self.yield_strength.value(), self.euler().value(), curve)
        let squash = self.section.area.value() * self.yield_strength.value();
        curve.reduction(squash, self.euler().value())
    }

    /// EN 1993-1-1's buckling resistance `χ A f_y` (material factor 1).
    #[must_use]
    pub fn resistance(&self, curve: Curve) -> Newtons {
        Newtons::new(self.reduction(curve) * self.section.area.value() * self.yield_strength.value())
    }

    /// What it carries once buckled and bowed `bow` at its middle: its central hinge's plastic moment over the bow,
    /// `M_p / δ`, never more than the load it buckled at.
    #[must_use]
    pub fn after_buckling(&self, bow: Meters, buckled_at: Newtons) -> Newtons {
        let plastic = NewtonMeters::new(self.weak_plastic() * self.yield_strength.value());
        let d = bow.value();
        if d <= 0.0 {
            return buckled_at;
        }
        Newtons::new(det::min(plastic.value() / d, buckled_at.value()))
    }

    /// The weaker axis' plastic modulus.
    fn weak_plastic(&self) -> f64 {
        let (major, minor) = (self.section.major, self.section.minor);
        if major.second_moment.value() <= minor.second_moment.value() {
            major.plastic.value()
        } else {
            minor.plastic.value()
        }
    }
}

#[cfg(test)]
mod tests;
