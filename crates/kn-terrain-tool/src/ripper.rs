//! A ripper's narrow shank (`terrain.md` §4.2 C): Godwin and Spoor's two failures, a crescent to the surface above
//! the critical depth and the soil flowing round the shank below it.

mod shank;

#[cfg(test)]
mod tests;

pub use shank::{RipForce, lateral_factors, rip};
