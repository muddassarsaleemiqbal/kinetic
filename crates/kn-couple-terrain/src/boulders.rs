//! Boulders in the ground (`terrain.md` §3.9): latent until something digs down to one, and a rigid body from then on.

mod dug;
mod latent;

#[cfg(test)]
mod tests;

pub use dug::Boulders;
pub use latent::{Stone, StoneKey, Stones};
