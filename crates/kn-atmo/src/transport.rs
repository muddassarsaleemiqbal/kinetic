//! The air's transport properties (`air-water-atmosphere.md` §1.2): its dynamic viscosity by Sutherland's law and its
//! speed of sound.
//!
//! Sutherland's law in ISO 2533's form (ISO 2533:1975 §2.10, eq. 22; White, *Fluid Mechanics*, 7th ed. 2011, §1.7):
//! `μ = β_s T^(3/2) / (T + S)`, `β_s` = 1.458e-6 kg/(m·s·K^½), `S` = 110.4 K. The speed of sound is the ideal gas's,
//! `a = √(κ R T)` (ISO 2533 eq. 17), with the moist mixture's gas constant where the air holds vapour.

use kn_units::{Kelvin, MetersPerSecond, PascalSeconds};

use crate::isa::GAMMA;

/// Sutherland's constant `β_s` (ISO 2533 Table 1), kg/(m·s·K^½).
const BETA_S: f64 = 1.458e-6;
/// Sutherland's temperature `S` (ISO 2533 Table 1), K.
const SUTHERLAND: f64 = 110.4;

/// The dynamic viscosity of air at `temperature` (Sutherland's law, ISO 2533's constants).
#[must_use]
pub fn dynamic_viscosity(temperature: Kelvin) -> PascalSeconds {
    let t = temperature.value();
    PascalSeconds::new(BETA_S * t * kn_math::det::sqrt(t) / (t + SUTHERLAND))
}

/// The speed of sound in a gas of specific gas constant `gas_constant` (J/(kg·K)) at `temperature`, `√(κ R T)`.
#[must_use]
pub fn speed_of_sound(temperature: Kelvin, gas_constant: f64) -> MetersPerSecond {
    MetersPerSecond::new(kn_math::det::sqrt(GAMMA * kn_math::det::max(gas_constant, 0.0) * temperature.value()))
}

#[cfg(test)]
mod tests {
    use kn_units::Kelvin;

    use super::dynamic_viscosity;

    /// ATMO-03: Sutherland's viscosity at 288.15 K is ISO 2533's 1.7894e-5 Pa·s, and at 220 and 320 K the law's own
    /// values by hand (1.4400e-5 and 1.9391e-5 Pa·s), within 0.1 %.
    #[test]
    fn atmo_03_sutherland_viscosity() {
        for (t, want) in [(220.0, 1.439_96e-5), (288.15, 1.7894e-5), (320.0, 1.939_14e-5)] {
            let mu = dynamic_viscosity(Kelvin::new(t).unwrap()).value();
            assert!(((mu - want) / want).abs() < 1e-3, "{t} K: {mu}");
        }
    }
}
