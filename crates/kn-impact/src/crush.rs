//! A thin-walled tube folding along its axis (`damage-wear-impacts.md` §3.1): the super-folding element of Wierzbicki
//! and Abramowicz (*On the crushing mechanics of thin-walled structures*, ASME J. Appl. Mech. 50, 1983) as
//! Abramowicz and Jones fitted it (*Dynamic axial crushing of square tubes*, Int. J. Impact Eng. 2(2), 1984; *…of
//! circular tubes*, 2(3), 1984). For a square or rectangular tube of mean side `b̄` and wall `t` in a material of flow
//! stress `σ₀`:
//!
//! ```text
//! H = 0.99 b̄^(2/3) t^(1/3),   P_m = 13.06 σ₀ b̄^(1/3) t^(5/3),   P_max = 1.65 P_m,   δ_max = 0.73 L
//! ```
//!
//! and for a round tube of mean diameter `D`, `P_m = 6.0 σ₀ t² √(D/t)` and `δ_max = 0.75 L`. At a crush speed `v`
//! the folds strain at about `0.25 v / H`, and the flow stress rises by Cowper and Symonds's law (*Strain hardening
//! and strain-rate effects in the impact loading of cantilever beams*, Brown Univ. report 28, 1957; Jones, *Structural
//! Impact*, 2nd ed. 2012, ch. 8): `P_dyn / P_m = 1 + (ε̇ / D)^(1/q)`.

mod hinge;

use kn_math::det;
use kn_units::{Joules, Meters, MetersPerSecond, Newtons, Pascals};

/// Cowper and Symonds's constants for a metal: `D`, 1/s, and `q`.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct RateLaw {
    /// `D`, 1/s.
    pub d: f64,
    /// `q`.
    pub q: f64,
}

impl RateLaw {
    /// Symonds's hot-rolled mild steel: `D` 40.4 1/s, `q` 5.
    pub const MILD_STEEL: Self = Self { d: 40.4, q: 5.0 };

    /// The flow stress's rise at strain rate `rate`, 1/s: `1 + (ε̇/D)^(1/q)`.
    #[must_use]
    pub fn factor(&self, rate: f64) -> f64 {
        if rate <= 0.0 || self.d <= 0.0 || self.q <= 0.0 {
            return 1.0;
        }
        1.0 + det::pow(rate / self.d, 1.0 / self.q)
    }
}

/// A thin-walled tube's section.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Tube {
    /// A square or rectangular tube: its two sides (as Abramowicz and Jones measured them) and its wall.
    Box {
        /// One side.
        a: Meters,
        /// The other side.
        b: Meters,
        /// Wall thickness.
        wall: Meters,
    },
    /// A round tube: its mean diameter and its wall.
    Round {
        /// Mean diameter.
        diameter: Meters,
        /// Wall thickness.
        wall: Meters,
    },
}

impl Tube {
    /// The half-wavelength of one fold (a box's; a round tube's by the same fit on its diameter).
    #[must_use]
    pub fn fold(&self) -> Meters {
        let (side, t) = self.mean_side();
        Meters::new(0.99 * det::pow(side, 2.0 / 3.0) * det::pow(t, 1.0 / 3.0))
    }

    /// The mean side `b̄ = ½ (a + b)` or the diameter, and the wall, m.
    fn mean_side(&self) -> (f64, f64) {
        match *self {
            Self::Box { a, b, wall } => (0.5 * (a.value() + b.value()), wall.value()),
            Self::Round { diameter, wall } => (diameter.value(), wall.value()),
        }
    }

    /// Its static mean crushing force at flow stress `flow`.
    #[must_use]
    pub fn mean_force(&self, flow: Pascals) -> Newtons {
        let (s, t) = self.mean_side();
        let sigma = flow.value();
        Newtons::new(match self {
            Self::Box { .. } => 13.06 * sigma * det::pow(s, 1.0 / 3.0) * det::pow(t, 5.0 / 3.0),
            Self::Round { .. } => 6.0 * sigma * t * t * det::sqrt(s / t),
        })
    }

    /// Its mean crushing force crushed at `speed` with the metal's `rate` law.
    #[must_use]
    pub fn dynamic_force(&self, flow: Pascals, speed: MetersPerSecond, rate: RateLaw) -> Newtons {
        let h = self.fold().value();
        let strain_rate = if h > 0.0 { 0.25 * speed.value().abs() / h } else { 0.0 };
        Newtons::new(self.mean_force(flow).value() * rate.factor(strain_rate))
    }

    /// The first fold's peak force, without a crush initiator.
    #[must_use]
    pub fn peak_force(&self, flow: Pascals) -> Newtons {
        Newtons::new(1.65 * self.mean_force(flow).value())
    }

    /// The stroke a length `length` folds through before it is solid.
    #[must_use]
    pub fn stroke(&self, length: Meters) -> Meters {
        let share = match self {
            Self::Box { .. } => 0.73,
            Self::Round { .. } => 0.75,
        };
        Meters::new(share * length.value())
    }

    /// The work it takes to crush it by `crush` at its static mean force (no more than its stroke allows).
    #[must_use]
    pub fn work(&self, flow: Pascals, crush: Meters, length: Meters) -> Joules {
        let d = det::min(crush.value().max(0.0), self.stroke(length).value());
        Joules::new(self.mean_force(flow).value() * d)
    }
}

#[cfg(test)]
mod tests;
