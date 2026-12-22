//! The jet that leaves an exhaust pipe, and the soot it lays on what stands in it (`PLAN.md` §21.2a).
//!
//! - **The jet** (Chen and Rodi, *Vertical Turbulent Buoyant Jets*, 1980; Fischer et al. 1979): past its core, its speed on its axis
//!   falls as `6.2 (ρ_0 / ρ_a)^½ D / x` and what it carries as `5.0 (ρ_0 / ρ_a)^½ D / x`; across, both fall as `e^(−(r / b x)²)`,
//!   `b` 0.107 and 0.127.
//! - **Its soot** is far too fine to be thrown onto a panel: heat drives it there. A grain in a gas with a slope of temperature
//!   drifts down it at `0.55 ν ∇T / T` (Waldmann and Schmitt 1966), and the slope at a panel is what its heat goes by, `St U Pr
//!   ΔT / ν`. So a cold panel in a hot jet blackens, and one as hot as the gas does not. `St` is a flat plate's 0.0037
//!   (`0.0296 Re^(−1/5) Pr^(−2/3)` at `Re` 10⁵).

use kn_math::det;

use super::Emissions;
use super::mouth::{Breath, Mouth, Outside};
use super::runner::PRANDTL;
use crate::gas::R;

/// How far down a slope of temperature soot drifts.
const DRIFTS: f64 = 0.55;
/// A flat plate's Stanton number.
const STANTON: f64 = 0.0037;

/// A jet from a pipe's mouth into still air.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Plume {
    /// The pipe's bore, m, times the root of the gas's density over the air's.
    reach: f64,
    /// What it leaves the mouth with: its speed, m/s, its temperature over the air's, K, and its soot, kg/kg.
    leaves: [f64; 3],
    /// The air's temperature, K, and pressure, Pa.
    air: (f64, f64),
}

/// The jet at a point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Whiff {
    /// Its speed, m/s.
    pub speed: f64,
    /// Its temperature, K.
    pub temperature: f64,
    /// Its soot, kg/m³.
    pub soot: f64,
}

impl Mouth {
    /// The jet of `gas` that leaves it as `breath` says, into `air`.
    #[must_use]
    pub fn plume(&self, gas: &Emissions, breath: &Breath, air: &Outside) -> Plume {
        let thick = air.pressure / (R * air.temperature.max(1.0));
        let soot = if gas.flow > 0.0 { gas.black.max(0.0) / gas.flow } else { 0.0 };
        Plume {
            reach: self.bore * det::sqrt(breath.density / thick),
            leaves: [breath.speed, breath.temperature - air.temperature, soot],
            air: (air.temperature, air.pressure),
        }
    }
}

impl Plume {
    /// The jet `along` its axis from the mouth and `off` it, m.
    #[must_use]
    pub fn at(&self, along: f64, off: f64) -> Whiff {
        let [speed, warmer, soot] = self.leaves;
        let x = along.max(1e-6);
        let share = |most: f64, wide: f64| {
            let r = off / (wide * x);
            (most * self.reach / x).min(1.0) * det::exp(-r * r)
        };
        let (moves, holds) = (share(6.2, 0.107), share(5.0, 0.127));
        let temperature = self.air.0 + warmer * holds;
        Whiff { speed: speed * moves, temperature, soot: soot * holds * self.air.1 / (R * temperature) }
    }
}

impl Whiff {
    /// The soot it lays on a panel at `wall` K, kg/(m²·s).
    #[must_use]
    pub fn blackens(&self, wall: f64) -> f64 {
        let colder = (self.temperature - wall).max(0.0) / self.temperature.max(1.0);
        DRIFTS * PRANDTL * STANTON * self.speed * colder * self.soot
    }
}

#[cfg(test)]
mod tests;
