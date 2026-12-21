//! The room a fire burns in, well mixed (`damage-wear-impacts.md` §7.1–7.2).
//!
//! - The fire uses oxygen at Huggett's 13.1 MJ released per kilogram consumed (*Fire and Materials* 4(2), 1980). For
//!   a hydrocarbon the moles of water and CO₂ made are close to the moles of oxygen used, so the room's moles stay
//!   the same and only the oxygen's share falls.
//! - Less oxygen burns the pool more slowly, by Peatross and Beyler's fit (*Fire Safety Science* 5, 1997): the rate
//!   falls linearly with the oxygen's share and reaches nothing at 11 %, `(X_O₂ − 0.11) / (0.21 − 0.11)` of its free
//!   value (taken here with fresh air's 0.2095 at the top, so a pool in fresh air burns at its free rate).
//! - The flame goes out when the oxygen falls below its limiting share, 0.14 for a hydrocarbon (SFPE Handbook,
//!   5th ed., ch. 17, Beyler), and stays out until the world lights it again.
//! - A CO₂ discharge, vented so the pressure holds, dilutes the room: each part `q dt / V` of fresh CO₂ pushes out the
//!   same part of the mixture, integrated exactly as `X ← X e^(−q dt/V)`.

use kn_math::det;
use kn_units::{CubicMeters, CubicMetersPerSecond, Seconds, Watts};

use crate::pool::Pool;

/// The energy released per kilogram of oxygen consumed, J/kg (Huggett 1980).
pub const HUGGETT: f64 = 13.1e6;
/// Oxygen's molar mass, kg/mol.
const OXYGEN_MOLAR_MASS: f64 = 0.032;
/// Moles of gas per cubic metre at 101 325 Pa and 20 °C, `p / (R T)`.
const MOLES_PER_CUBIC_METRE: f64 = 101_325.0 / (8.314_462_618 * 293.15);
/// The oxygen share below which a hydrocarbon flame goes out.
pub const LIMITING_OXYGEN: f64 = 0.14;
/// The oxygen share at which Peatross and Beyler's burning rate reaches nothing.
pub const SMOTHERED: f64 = 0.11;
/// Fresh air's oxygen share.
pub const AIR_OXYGEN: f64 = 0.2095;

/// A closed room with one fire.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Room {
    /// Its free volume.
    pub volume: CubicMeters,
    /// The oxygen's share of its gas by volume.
    pub oxygen: f64,
    /// The CO₂'s share of its gas by volume, from a discharge.
    pub carbon_dioxide: f64,
    /// Whether its fire still burns.
    pub burning: bool,
}

impl Room {
    /// A room of fresh air with its fire alight.
    #[must_use]
    pub fn alight(volume: CubicMeters) -> Self {
        Self { volume, oxygen: AIR_OXYGEN, carbon_dioxide: 0.0, burning: true }
    }

    /// The share of its free rate the pool burns at in this room's oxygen (Peatross and Beyler), 0 once out.
    #[must_use]
    pub fn oxygen_factor(&self) -> f64 {
        if self.burning { ((self.oxygen - SMOTHERED) / (AIR_OXYGEN - SMOTHERED)).clamp(0.0, 1.0) } else { 0.0 }
    }

    /// Burns `pool` for `dt` while `discharge` of CO₂ floods in, and gives the heat it released over the step.
    pub fn step(&mut self, pool: &Pool, discharge: CubicMetersPerSecond, dt: Seconds) -> Watts {
        let volume = self.volume.value().max(f64::MIN_POSITIVE);
        let heat = pool.heat_release().value() * self.oxygen_factor();
        let used = heat / HUGGETT / OXYGEN_MOLAR_MASS * dt.value();
        self.oxygen = (self.oxygen - used / (MOLES_PER_CUBIC_METRE * volume)).max(0.0);
        let kept = det::exp(-discharge.value().max(0.0) * dt.value() / volume);
        self.oxygen *= kept;
        self.carbon_dioxide = 1.0 - (1.0 - self.carbon_dioxide) * kept;
        if self.oxygen < LIMITING_OXYGEN {
            self.burning = false;
        }
        Watts::new(heat)
    }
}

#[cfg(test)]
mod tests;
