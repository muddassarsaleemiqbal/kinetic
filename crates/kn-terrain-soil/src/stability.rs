//! How high a cut face stands (`terrain.md` §3, §4.3): Culmann's planar wedge and Rankine's tension crack.

mod face;

#[cfg(test)]
mod tests;

pub use face::{culmann_height, tension_crack_depth};
