//! Terzaghi's ultimate bearing capacity with Vesić's factors and De Beer's shape factors (`terrain.md` §3.1): the
//! cap on the pressure under a deep plate in soft soil, and the strength under a bucket's back or an outrigger pad.

mod capacity;

#[cfg(test)]
mod tests;

pub use capacity::{Factors, Footing, Founded, Shape, capacity, factors, local_shear};
