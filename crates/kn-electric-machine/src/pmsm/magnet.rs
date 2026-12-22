//! A machine's magnets: how hot and how hard pushed back they may be before they lose strength for good.
//!
//! A sintered magnet's flux density falls along `B = μ₀ μ_r H + r B_r(T)` as the field `H` against it grows, `r` the share of its
//! strength it still has, until the field reaches its coercivity `H_cJ(T)`, where it gives way (a data sheet's
//! demagnetisation curve and its knee; Hendershot & Miller, *Design of Brushless Permanent-Magnet Machines*, 2010, ch. 2).
//! In a machine the iron and the air gap hold it at a share `w` of its remanence with no current, and a current along the
//! direct axis moves its flux with the machine's, `S = w B_r,20 k L_d i_d / ψ₂₀`, `k` the share of the stator's flux that goes
//! through the magnets and not round them, across the slots and the rotor's bridges. So the field in it is `(w r B_r + S − r B_r) / (μ₀ μ_r)`, and it stays within
//! the coercivity while
//!
//! `r ≤ (μ₀ μ_r H_cJ(T) + S) / ((1 − w) B_r(T))`.
//!
//! Past that it falls to this share and stays there when it cools (irreversible loss). `B_r` and `H_cJ` both fall linearly
//! with temperature by the data sheet's coefficients. The magnet is one body here: a real one gives way first at the corners
//! that see most field.

/// The permeability of free space, H/m.
const MU_0: f64 = 1.256_637_062_12e-6;

/// A machine's magnet material and how the machine holds it.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Magnet {
    /// Its remanence at 20 °C, T.
    pub remanence: f64,
    /// Its intrinsic coercivity at 20 °C, A/m.
    pub coercivity: f64,
    /// Its remanence's and its coercivity's temperature coefficients, per kelvin.
    pub coefficients: (f64, f64),
    /// Its recoil permeability, relative.
    pub recoil: f64,
    /// The share of its remanence it works at in the machine with no current.
    pub working: f64,
    /// The share of the direct axis's inductance whose flux goes through it.
    pub linked: f64,
}

impl Magnet {
    /// The share of its strength it can hold at `celsius` with a direct-axis current moving the machine's flux by `reaction`,
    /// a share of the magnet's own at 20 °C (`L_d i_d / ψ₂₀`, negative against it): 1 or more, it loses nothing.
    #[must_use]
    pub fn holds(&self, celsius: f64, reaction: f64) -> f64 {
        let (br, hc) = self.coefficients;
        let past = celsius - 20.0;
        let at_20 = self.remanence;
        let remanence = kn_math::det::max(at_20 * (1.0 + br * past), 1e-9);
        let coercivity = kn_math::det::max(self.coercivity * (1.0 + hc * past), 0.0);
        let against = MU_0 * self.recoil * coercivity + self.working * at_20 * self.linked * reaction;
        kn_math::det::max(against / ((1.0 - self.working) * remanence), 0.0)
    }
}

#[cfg(test)]
mod tests;
