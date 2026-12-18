//! The weather over the playable map (`weather-synoptic.md` §6): the air at one place from the driver, and a grid of
//! it read between cell centres.

pub mod air;
pub mod field;

pub use air::{Ground, Sample, sample};
pub use field::Grid;

#[cfg(test)]
mod tests;
