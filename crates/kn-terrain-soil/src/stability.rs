//! How high a cut face stands (`terrain.md` §3, §4.3): Culmann's planar wedge and Rankine's tension crack, and Bishop's
//! slices for a face with a load behind it.

mod face;
mod slip;

#[cfg(test)]
mod tests;

pub use face::{culmann_height, flooded_crack, tension_crack_depth};
pub use slip::{Slice, Slip};
