//! Reece's fundamental earthmoving equation (`terrain.md` §4.1).

mod tip;
mod wedge;

#[cfg(test)]
mod tests;

pub use tip::tip;
pub(crate) use wedge::least;
pub use wedge::{Cut, CutFactors, MAX_RAKE, Tool, cut, cut_factors};
