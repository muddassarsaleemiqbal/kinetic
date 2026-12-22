//! The exhaust after the cylinders (`machines-engines.md` §4): what the cycles make (soot, unburnt fuel, NOx, oil
//! mist) and the aftertreatment that takes it (an oxidation catalyst, a particulate filter and an SCR catalyst).
//!
//! The aftertreatment is its own stepped part: it reads the engine's [`Emissions`] each step and returns the back
//! pressure the engine reads next step (`engine::Inputs::back_pressure`), so the filter's loading raises the pumping.

mod after;
pub(crate) mod formation;
mod regen;
#[cfg(test)]
mod tests;

pub use after::{Aftertreatment, Doc, Dpf, Scr, Treated};
pub use formation::{Emissions, nox_index, soot_index};
pub use regen::Regenerator;
