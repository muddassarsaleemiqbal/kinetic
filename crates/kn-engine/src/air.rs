//! The mean-value air path: filter, turbocharger or supercharger, charge cooler, throttle, manifolds and EGR, compiled from the placed
//! parts into a fixed topology stepped once a 240 Hz step (`machines-engines.md` §1 and §2.2–§2.3). It stays inside
//! `kn-engine`, never a general `kn-net` gas network (the pre-validation's largest hidden cost).

mod blower;
mod compressor;
mod path;
pub mod runners;
#[cfg(test)]
mod tests;
mod turbine;

pub use blower::{Blower, Moves};
pub use compressor::{Compressor, CompressorPoint};
pub use path::{AirInputs, AirPath, AirState, Turbo};
pub use turbine::{Rotor, Turbine, TurbinePoint};
