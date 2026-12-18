//! Twisting a member whose section warps (`damage-wear-structure.md` §3.2; plan 1.25): non-uniform torsion
//! (Vlasov's theory; Timoshenko and Gere, *Theory of Elastic Stability*, 2nd ed. 1961, §5.2; Trahair, *Flexural-
//! Torsional Buckling of Structures*, 1993, ch. 10). A torque `T` is carried by St Venant's shear and by the warping
//! of the section, `G I_t φ' − E I_w φ''' = T`. For a cantilever held against warping at its root and free at its
//! tip, with `κ = √(G I_t / E I_w)`:
//!
//! ```text
//! φ'(x) = T / (G I_t) · (1 − cosh κ(L − x) / cosh κL),   φ(L) = T / (G I_t) · (L − tanh(κL) / κ)
//! σ_w = E ω_max φ''(0) = E ω_max · T κ tanh(κL) / (G I_t)
//! ```
//!
//! An I's largest sectorial coordinate is at its flange tips, `ω_max = (h − t_f) b / 4`. A closed section's warping
//! is negligible, and it twists as St Venant's, `T L / (G I_t)`.

use kn_math::det;
use kn_units::{Meters, MetersToFourth, MetersToSixth, NewtonMeters, Pascals, Radians, SquareMeters};

/// A cantilever twisted by a torque at its tip, held against warping at its root.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Twisted {
    /// Its length.
    pub length: Meters,
    /// St Venant's torsion constant `I_t`.
    pub torsion: MetersToFourth,
    /// The warping constant `I_w`.
    pub warping: MetersToSixth,
    /// The largest sectorial coordinate `ω_max` (zero for a closed section).
    pub sectorial: SquareMeters,
    /// Young's modulus.
    pub modulus: Pascals,
    /// The shear modulus.
    pub shear_modulus: Pascals,
}

impl Twisted {
    /// `κ = √(G I_t / E I_w)`, or none for a section that does not warp.
    fn kappa(&self) -> Option<f64> {
        let (gj, ew) = (self.shear_modulus.value() * self.torsion.value(), self.modulus.value() * self.warping.value());
        (gj > 0.0 && ew > 0.0).then(|| det::sqrt(gj / ew))
    }

    /// The tip's twist under `torque`.
    #[must_use]
    pub fn twist(&self, torque: NewtonMeters) -> Radians {
        let gj = self.shear_modulus.value() * self.torsion.value();
        if gj <= 0.0 {
            return Radians::new(f64::INFINITY);
        }
        let l = self.length.value();
        let held = self.kappa().map_or(0.0, |k| det::tanh(k * l) / k);
        Radians::new(torque.value() / gj * (l - held))
    }

    /// The largest warping normal stress, at the root's flange tips, under `torque`.
    #[must_use]
    pub fn warping_stress(&self, torque: NewtonMeters) -> Pascals {
        let gj = self.shear_modulus.value() * self.torsion.value();
        let Some(k) = self.kappa() else { return Pascals::new(0.0) };
        let curvature = torque.value() * k * det::tanh(k * self.length.value()) / gj;
        Pascals::new(self.modulus.value() * self.sectorial.value() * curvature)
    }
}

#[cfg(test)]
mod tests;
