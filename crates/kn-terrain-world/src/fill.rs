//! The fill layer (`terrain.md` §2.4, §3.7): soil laid on a cell's native bank that stands as ground, keeping its kind
//! and its exact mass, from the loose density a plough leaves it at to its bank density where wheels have pressed it.

mod layer;
mod roll;
mod strength;

#[cfg(test)]
mod tests;

pub use layer::{Fill, Layer};
pub use strength::Packed;
