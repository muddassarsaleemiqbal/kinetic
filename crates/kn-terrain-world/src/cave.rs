//! Cut-face caving (`terrain.md` §4.3): a face steeper than its soil holds fails on Culmann's plane, its crest drops
//! to the height the soil holds over that run, and the failed bank becomes loose soil of exactly its mass.

mod face;
mod pass;

#[cfg(test)]
mod tests;

pub use face::{GRAVITY, stable_height};
pub use pass::{MARCH, cave_pass};
