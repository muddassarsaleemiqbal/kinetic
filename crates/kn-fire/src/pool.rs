//! A burning pool (`damage-wear-impacts.md` §7.2): Babrauskas's burning rate for a pool of diameter `D`
//! (*Estimating large pool fire burning rates*, Fire Technology 19(4), 1983; SFPE *Handbook of Fire Protection
//! Engineering*, 5th ed. 2016, ch. 26):
//!
//! ```text
//! ṁ″ = ṁ″_∞ (1 − e^(−kβ D)),   Q̇ = χ ṁ″ A ΔH_c
//! ```
//!
//! with the fuel's large-pool rate `ṁ″_∞`, its extinction-absorption `kβ`, its heat of combustion `ΔH_c` and the
//! burning's efficiency `χ`. A pool not round burns as the round pool of its area.

use core::f64::consts::PI;

use kn_math::det;
use kn_units::{SquareMeters, Watts};

/// A fuel's burning constants.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Fuel {
    /// The large-pool mass burning rate `ṁ″_∞`, kg/(m²·s).
    pub rate: f64,
    /// The extinction-absorption coefficient `kβ`, 1/m.
    pub k_beta: f64,
    /// The heat of combustion `ΔH_c`, J/kg.
    pub heat: f64,
    /// The burning's efficiency `χ`.
    pub efficiency: f64,
}

impl Fuel {
    /// Diesel: ṁ″_∞ 0.045 kg/(m²·s), kβ 2.1 1/m (Babrauskas 1983, table 1), ΔH_c 42.6 MJ/kg and χ 0.80 (the design's
    /// §7.2).
    pub const DIESEL: Self = Self { rate: 0.045, k_beta: 2.1, heat: 42.6e6, efficiency: 0.80 };
    /// Petrol: ṁ″_∞ 0.055, kβ 2.1, ΔH_c 43.7 MJ/kg, χ 0.85.
    pub const PETROL: Self = Self { rate: 0.055, k_beta: 2.1, heat: 43.7e6, efficiency: 0.85 };
}

/// A burning pool.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pool {
    /// Its fuel.
    pub fuel: Fuel,
    /// Its area.
    pub area: SquareMeters,
}

impl Pool {
    /// Its free-burning mass rate, kg/s.
    #[must_use]
    pub fn burning_rate(&self) -> f64 {
        let a = self.area.value().max(0.0);
        let diameter = det::sqrt(4.0 * a / PI);
        self.fuel.rate * (1.0 - det::exp(-self.fuel.k_beta * diameter)) * a
    }

    /// Its free-burning heat release.
    #[must_use]
    pub fn heat_release(&self) -> Watts {
        Watts::new(self.fuel.efficiency * self.burning_rate() * self.fuel.heat)
    }
}

#[cfg(test)]
mod tests;
