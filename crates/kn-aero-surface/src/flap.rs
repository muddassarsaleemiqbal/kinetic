//! A plain hinged flap, aileron, elevator or rudder: its lift and moment increments and its hinge moment, by thin
//! airfoil theory (§2.3; Glauert, *Theoretical relationships for an aerofoil with hinged flap*, ARC R&M 1095, 1927;
//! Anderson, *Fundamentals of Aerodynamics*, §4.8; Etkin & Reid, *Dynamics of Flight*, 1996, ch. 2).
//!
//! With the hinge at `x/c = 1 − E` and `cos θ_f = 2E − 1`, the flap deflected by `δ` (trailing edge down positive):
//!
//! ```text
//! Δc_l    = a₀ τ η δ,                      τ = 1 − (θ_f − sin θ_f)/π
//! Δc_m,c/4 = −½ sin θ_f (1 − cos θ_f) η δ   (π/4 (A₂ − A₁))
//! C_h     = b₁ α + b₂ η δ,                 positive trailing edge down, on the flap's own chord
//! b₁ = −I_α / 4E²,   b₂ = −((π − θ_f)/π · I_α + I_δ) / 4E²
//! I_α = 4 ((π − θ_f)(cos θ_f − ½) + sin θ_f (1 − ½ cos θ_f)),   I_δ = (2 sin θ_f/π)(cos θ_f (π − θ_f) + sin θ_f)
//! ```
//!
//! `I_α` and `I_δ` are the thin-airfoil pressure difference `Δc_p` times the arm to the hinge integrated over the flap,
//! for unit α and for the flap's own camber; `I_δ`'s logarithmic part (the sum `Σ sin nθ_f sin nθ / n`) integrates in
//! closed form by parts. §2.3's `ΔC_m` carries a ¼ where thin-airfoil theory gives ½; this is the latter. `η` is the
//! flap's effectiveness, 1 for thin-airfoil theory; real flaps lose some past 10–15° (it is the builder's number).

use core::f64::consts::PI;

use kn_math::det;
use kn_units::Radians;

use crate::Section;

/// A plain flap on a strip.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Flap {
    /// Flap chord over the section's chord, `E`.
    pub chord_ratio: f64,
    /// Deflection, trailing edge down positive (read from the hinge joint each step).
    pub deflection: Radians,
    /// Effectiveness `η`, 1 for thin-airfoil theory.
    pub effectiveness: f64,
}

impl Flap {
    /// A flap of chord ratio `chord_ratio`, undeflected, with thin-airfoil effectiveness.
    #[must_use]
    pub const fn new(chord_ratio: f64) -> Self {
        Self { chord_ratio, deflection: Radians::new(0.0), effectiveness: 1.0 }
    }

    /// The hinge angle `θ_f`.
    fn hinge(&self) -> f64 {
        det::acos(det::clamp(2.0 * self.chord_ratio - 1.0, -1.0, 1.0))
    }

    /// Glauert's flap effectiveness factor `τ = ∂α₀/∂δ`.
    #[must_use]
    pub fn tau(&self) -> f64 {
        let theta = self.hinge();
        1.0 - (theta - det::sin(theta)) / PI
    }

    /// The section with this flap set: its zero-lift angle moved by `−τ η δ` (so its stall comes sooner with the flap
    /// down, as a real flap's does) and its quarter-chord moment by `Δc_m`.
    #[must_use]
    pub fn applied(&self, section: Section) -> Section {
        let theta = self.hinge();
        let delta = self.effectiveness * self.deflection.value();
        let moment = -0.5 * det::sin(theta) * (1.0 - det::cos(theta)) * delta;
        Section {
            zero_lift: Radians::new(section.zero_lift.value() - self.tau() * delta),
            moment: section.moment + moment,
            ..section
        }
    }

    /// The hinge moment's slopes `(b₁, b₂)`, per radian of angle of attack and of deflection.
    #[must_use]
    pub fn hinge_slopes(&self) -> (f64, f64) {
        let theta = self.hinge();
        let (sin, cos) = det::sin_cos(theta);
        let i_alpha = 4.0 * ((PI - theta) * (cos - 0.5) + sin * (1.0 - 0.5 * cos));
        let i_delta = 2.0 * sin / PI * (cos * (PI - theta) + sin);
        let e2 = 4.0 * self.chord_ratio * self.chord_ratio;
        (-i_alpha / e2, -((PI - theta) / PI * i_alpha + i_delta) / e2)
    }

    /// The hinge moment coefficient at angle of attack `alpha` (on the flap's chord; positive trailing edge down).
    #[must_use]
    pub fn hinge_coefficient(&self, alpha: Radians) -> f64 {
        let (b1, b2) = self.hinge_slopes();
        b1 * alpha.value() + b2 * self.effectiveness * self.deflection.value()
    }
}

#[cfg(test)]
mod tests;
