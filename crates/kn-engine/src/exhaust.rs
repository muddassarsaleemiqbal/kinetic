//! The exhaust after the cylinders (`machines-engines.md` §4): what the cycles make (soot, unburnt fuel, NOx, oil
//! mist) and the aftertreatment that takes it (an oxidation catalyst, a particulate filter and an SCR catalyst).
//!
//! The aftertreatment is its own stepped part: it reads the engine's [`Emissions`] each step and returns the back
//! pressure the engine reads next step (`engine::Inputs::back_pressure`), so the filter's loading raises the pumping.
//!
//! [`Mouth`] is where it leaves the pipe: its speed and pulses, its smoke and the steam it shows;
//! [`RainCap`] the flap on an upright one.

mod after;
mod cap;
pub(crate) mod formation;
mod mouth;
mod regen;
mod steam;
#[cfg(test)]
mod tests;

pub use after::{Aftertreatment, Doc, Dpf, Scr, Treated};
pub use cap::RainCap;
pub use formation::{Emissions, nox_index, soot_index};
pub use mouth::{Breath, Mouth, Outside};
pub use regen::Regenerator;
pub use steam::{Steam, vapour};
