//! Granular discharge from a tilted bucket's mouth (`terrain.md` §4.2 A).

mod beverloo;

pub use beverloo::{BEVERLOO_C, BEVERLOO_K, arch, circular_discharge, slot_discharge};

#[cfg(test)]
mod tests;
