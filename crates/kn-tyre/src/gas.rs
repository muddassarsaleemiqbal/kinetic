//! The tyre as a gas spring (`tyres.md` §3): the air in its cavity, the vertical stiffness that follows its pressure,
//! the rim bottoming on folded sidewalls, liquid ballast, the ways air leaves,
//! and the cuts that let it.

mod bead;
mod burst;
mod cavity;
mod cut;
mod leak;
mod spring;
#[cfg(test)]
mod tests;

pub use bead::{BEAD_GAP, Bead, LOOSE, SEATS};
pub use burst::{RENT, burst_pressure};
pub use cavity::{ATMOSPHERE, Cavity, R_AIR};
pub use cut::{Edge, Sidewall};
pub use leak::{AirLine, CRITICAL_RATIO, DISCHARGE, GAMMA, PERMEATION, bleed, mass_flow};
pub use spring::VerticalSpring;
