//! The exhaust after the cylinders (`machines-engines.md` §4): what the cycles make (soot, unburnt fuel, NOx, oil
//! mist) and the aftertreatment that takes it (an oxidation catalyst, a particulate filter and an SCR catalyst).
//!
//! The aftertreatment is its own stepped part: it reads the engine's [`Emissions`] each step and returns the back
//! pressure the engine reads next step (`engine::Inputs::back_pressure`), so the filter's loading raises the pumping.
//!
//! [`Mouth`] is where it leaves the pipe: its speed and pulses, its smoke and the steam it shows;
//! [`RainCap`] the flap on an upright one, [`Plume`] the jet past it and the soot it lays on what stands there, and [`Runner`]
//! the manifold and the pipe before the catalysts, which warm first and glow under load.

mod after;
mod cap;
pub(crate) mod formation;
mod mouth;
mod plume;
mod regen;
mod runner;
mod steam;
#[cfg(test)]
mod tests;
mod three_way;

pub use after::{Aftertreatment, DEF_FREEZES, Doc, Dpf, Scr, Treated};
pub use cap::RainCap;
pub use formation::{Emissions, flame, nox_index, soot_index, spark_nox_index, spark_soot_index};
pub use mouth::{Breath, Mouth, Outside};
pub use plume::{Plume, Whiff};
pub use regen::Regenerator;
pub use runner::{DRAPER, Runner};
pub use steam::{Steam, vapour};
pub use three_way::ThreeWay;
