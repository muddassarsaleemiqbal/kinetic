//! Continuous turbulence (`air-water-atmosphere.md` §4): MIL-F-8785C's scale lengths and intensities, and its Dryden
//! forming filters stepped at the simulation's rate from a stateless counter noise, so a body's turbulence is the same
//! on any thread count and after a save. The frozen von Kármán field, the default for bodies, builds on the same
//! scales.

mod dryden;
mod noise;
mod scales;

pub use dryden::{DrydenState, Gusts};
pub use noise::{gaussian, uniform};
pub use scales::{Scales, scales};

#[cfg(test)]
mod tests;
