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
use kn_units::{Kelvin, SquareMeters, Watts};

/// A fuel's burning constants.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Fuel {
    /// The large-pool mass burning rate `ṁ″_∞`, kg/(m²·s).
    pub rate: f64,
    /// The extinction-absorption coefficient `kβ`, 1/m.
    pub k_beta: f64,
    /// The heat of combustion `ΔH_c`, J/kg.
    pub heat: f64,
    /// The burning's efficiency `χ`.
    pub efficiency: f64,
    /// Its autoignition temperature: shut in with a surface this hot it lights with no spark.
    pub autoignition: Kelvin,
    /// How hot a surface has to be to light it as it drips on it in the open, where the vapour rises off before it is hot:
    /// the least that lit it on a steel plate (the University of Washington's vehicle fire tables, depts.washington.edu/vehfire,
    /// "recessed stainless steel plate"), for of many drops some light there.
    pub dripping: Kelvin,
    /// Its flash point: below it the liquid gives off too little vapour for a spark to light.
    pub flash_point: Kelvin,
    /// Its density, kg/m³.
    pub density: f64,
}

/// A temperature in °C, for the constants.
const fn celsius(c: f64) -> Kelvin {
    match Kelvin::from_celsius(c) {
        Some(k) => k,
        None => Kelvin::ABSOLUTE_ZERO,
    }
}

impl Fuel {
    /// Diesel: ṁ″_∞ 0.045 kg/(m²·s), kβ 2.1 1/m (Babrauskas 1983, table 1), ΔH_c 42.6 MJ/kg and χ 0.80 (the design's
    /// §7.2); it lights by itself at 210 °C, dripping on a surface at 543 °C (1,010 °F), and gives off enough
    /// vapour for a spark above 55 °C (§7.1).
    pub const DIESEL: Self = Self {
        rate: 0.045,
        k_beta: 2.1,
        heat: 42.6e6,
        efficiency: 0.80,
        autoignition: celsius(210.0),
        dripping: celsius(543.0),
        flash_point: celsius(55.0),
        density: 835.0,
    };
    /// Petrol: ṁ″_∞ 0.055, kβ 2.1, ΔH_c 43.7 MJ/kg, χ 0.85; autoignition 280 °C, dripping 613 °C
    /// (1,135 °F), flash point −43 °C.
    pub const PETROL: Self = Self {
        rate: 0.055,
        k_beta: 2.1,
        heat: 43.7e6,
        efficiency: 0.85,
        autoignition: celsius(280.0),
        dripping: celsius(613.0),
        flash_point: celsius(-43.0),
        density: 745.0,
    };
    /// Mineral hydraulic oil, and near enough engine oil: ṁ″_∞ 0.035, ΔH_c 40.0 MJ/kg and an autoignition of 340 °C (the
    /// design's §7.1–7.2), kβ 0.7 1/m (Babrauskas's for transformer oil), χ 0.80 and a flash point of 220 °C (typical);
    /// dripping 510 °C (950 °F, engine oil's).
    pub const HYDRAULIC_OIL: Self = Self {
        rate: 0.035,
        k_beta: 0.7,
        heat: 40.0e6,
        efficiency: 0.80,
        autoignition: celsius(340.0),
        dripping: celsius(510.0),
        flash_point: celsius(220.0),
        density: 870.0,
    };
}

/// A burning pool.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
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
