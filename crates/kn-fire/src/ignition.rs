//! When a fuel lights (`damage-wear-impacts.md` §7.1): all three legs of the fire triangle at once.
//!
//! - Fuel: a liquid, or its vapour.
//! - Oxygen: more than the limiting share, 0.14 for a hydrocarbon ([`crate::room::LIMITING_OXYGEN`]).
//! - Heat enough, one of:
//!   - a surface at or above the fuel's autoignition temperature, shut in with its vapour; in the open, where a leak
//!     drips on a manifold and its vapour rises off, some 300 K hotter ([`Fuel::dripping`]);
//!   - a spark of at least the minimum ignition energy, about 0.25 mJ for hydrocarbon vapour in air (NFPA 77, Annex;
//!     Babrauskas, *Ignition Handbook*, 2003, ch. 4), into a liquid at or above its flash point, so that vapour is
//!     there to light;
//!   - a lightning strike, whose channel heats any fuel it meets far past both.

use kn_units::{Joules, Kelvin};

use crate::pool::Fuel;
use crate::room::LIMITING_OXYGEN;

/// The least spark that lights hydrocarbon vapour in air, J.
pub const LEAST_SPARK: f64 = 0.25e-3;

/// What may light a fuel.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Source {
    /// A hot surface at this temperature, or a flame.
    Surface(Kelvin),
    /// A hot surface at this temperature in the open that the liquid drips on.
    Dripping(Kelvin),
    /// A spark of this energy into the fuel at this temperature.
    Spark {
        /// The spark's energy.
        energy: Joules,
        /// The fuel's temperature.
        fuel: Kelvin,
    },
    /// A lightning strike.
    Lightning,
}

/// Whether `source` lights `fuel` in air of `oxygen` share.
#[must_use]
pub fn ignites(fuel: &Fuel, source: Source, oxygen: f64) -> bool {
    if oxygen < LIMITING_OXYGEN {
        return false;
    }
    match source {
        Source::Surface(t) => t.value() >= fuel.autoignition.value(),
        Source::Dripping(t) => t.value() >= fuel.dripping.value(),
        Source::Spark { energy, fuel: t } => energy.value() >= LEAST_SPARK && t.value() >= fuel.flash_point.value(),
        Source::Lightning => true,
    }
}

#[cfg(test)]
mod tests;
