//! Boulders in the ground (`terrain.md` §3.9): latent until something digs down to one, and a rigid body from then on, which can
//! be broken and carried off.

mod aboard;
mod broken;
mod dug;
mod laid;
mod latent;
mod paving;

#[cfg(test)]
mod tests;

pub use broken::{fragments, halving};
pub use dug::Boulders;
pub(crate) use dug::ROCK;
pub use latent::{Stone, StoneKey, Stones};
pub(crate) use paving::Slab;
