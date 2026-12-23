//! How high a cut face stands (`terrain.md` §3, §4.3): Culmann's planar wedge and Rankine's tension crack, and Bishop's
//! slices for a face with a load behind it.

mod bank;
mod face;
mod slide;
mod slip;

#[cfg(test)]
mod tests;

pub use bank::{Balance, Bank, Circle, Holds, Turn};
pub use face::{culmann_height, flooded_crack, tension_crack_depth};
pub use slide::Hillside;
pub use slip::{Slice, Slip};
