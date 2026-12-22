//! The weather over the playable map (`weather-synoptic.md` §6): the air at one place from the driver and what the ground round
//! it does, and a grid of it read between cell centres.

pub mod air;
pub mod field;
mod relief;

pub use air::{Ground, Sample, sample};
pub use field::Grid;
pub use relief::Lie;

#[cfg(test)]
mod tests;
