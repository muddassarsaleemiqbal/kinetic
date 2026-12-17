//! Soil cut from the bank into a tool's ledger at its exact mass (`terrain.md` §2.4, §6.3).

mod bank;

#[cfg(test)]
mod tests;

pub use bank::{Taken, take};
