//! Helbing & Molnár's social force ("Social force model for pedestrian dynamics", *Phys. Rev. E* 51(5), 1995):
//! each walker accelerates towards where they mean to go and is pushed off others by an elliptical potential.

mod force;

pub use force::{Params, drive, repulsion};

#[cfg(test)]
mod tests;
