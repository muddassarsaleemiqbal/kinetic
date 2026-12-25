//! Cut-face caving (`terrain.md` §4.3): a face steeper than its soil holds fails on Culmann's plane, its crest drops
//! to the height the soil holds over that run, and the failed bank becomes loose soil of exactly its mass. Loads on the
//! ground behind a face break it sooner (`bear.rs`), and shoring holds it up (`shore.rs`).

mod around;
mod bear;
mod face;
mod pass;
mod shore;
mod stir;

#[cfg(test)]
mod bear_tests;
#[cfg(test)]
mod tests;

pub use bear::{Bearing, bear_pass};
pub use face::{GRAVITY, stable_height};
pub use pass::{MARCH, cave_pass};
pub use shore::Shore;
pub(crate) use stir::Stir;
