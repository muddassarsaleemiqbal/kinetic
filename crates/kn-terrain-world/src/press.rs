//! A contact pressing the ground (`terrain.md` §3.3, §3.7): the rut it leaves and the ground's memory of the
//! pressure that made it.

mod memory;
mod rut;

#[cfg(test)]
mod tests;

pub use memory::{PRESSURE_HIGH, PRESSURE_LOW};
