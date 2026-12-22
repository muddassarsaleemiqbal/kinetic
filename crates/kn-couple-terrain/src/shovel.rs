//! A hand shovel (`terrain.md` §4.2 E): a blade pushed into the bank along itself, levered to break the soil on it out, and
//! lifted with what it cut.

mod blade;

#[cfg(test)]
mod tests;

pub use blade::{Hold, Shovel, ShovelBlade};
