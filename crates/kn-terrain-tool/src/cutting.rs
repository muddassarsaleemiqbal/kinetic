//! Reece's fundamental earthmoving equation (`terrain.md` §4.1).

mod wedge;

#[cfg(test)]
mod tests;

pub(crate) use wedge::least;
pub use wedge::{Cut, CutFactors, MAX_RAKE, Tool, cut, cut_factors};
