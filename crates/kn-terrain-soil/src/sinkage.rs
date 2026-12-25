//! Pressure under a plate pressed into soil: Bekker's virgin curve with Reece's width correction, Wong's unloading
//! and reloading, and the compaction resistance that integrates them (`terrain.md` §3.1, §3.4).

mod bekker;
mod resistance;
mod rut;

#[cfg(test)]
mod tests;

pub use bekker::{Bekker, Plate, REFERENCE_WIDTH};
pub use resistance::compaction_resistance;
pub use rut::{Reload, Rut};
