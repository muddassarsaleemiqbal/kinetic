//! Continuous turbulence (`air-water-atmosphere.md` §4): MIL-F-8785C's scale lengths and intensities, and its Dryden
//! forming filters stepped at the simulation's rate from `kn_math::noise`'s stateless counter noise, so a body's
//! turbulence is the same on any thread count and after a save. The frozen von Kármán field, the default for bodies, is
//! built once per region by FFT, carried with the mean wind and scaled by the same intensities.

mod dryden;
mod field;
mod scales;

pub use dryden::{DrydenState, Gusts};
pub use field::{Drifting, FrozenField, turbulence, von_karman, von_karman_length};
pub use scales::{Scales, scales};

#[cfg(test)]
mod tests;
