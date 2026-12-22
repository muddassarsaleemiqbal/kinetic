//! Boulders in the ground (`terrain.md` §3.9): latent until something digs down to one, and a rigid body from then on, which can
//! be broken and carried off.

mod broken;
mod dug;
mod latent;

#[cfg(test)]
mod tests;

pub use broken::{fragments, halving};
pub use dug::Boulders;
pub use latent::{Stone, StoneKey, Stones};
