//! The shoes on the ground (`tracks.md` §4.2): each shoe's shear as a Dahl bristle, what a shoe holds on soil and on
//! rigid ground, the analytic belt's ground run of discrete shoes, and Wong's closed forms under uniform pressure.

mod belt;
mod bristle;
mod strength;
#[cfg(test)]
mod tests;
mod uniform;
mod worn;

pub use belt::{Belt, Slot, Wrench};
pub use bristle::{Bristle, hump, phi};
pub use strength::Plate;
pub use uniform::{compaction, sinkage, thrust};
pub use worn::Grousers;
