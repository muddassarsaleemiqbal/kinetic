//! The swept-volume cut (`terrain.md` §4.2 A).

mod clip;
mod stroke;

#[cfg(test)]
mod tests;

pub use stroke::{CellIndex, Passed, Stroke};
