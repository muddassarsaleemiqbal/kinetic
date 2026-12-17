//! A rigid body on the ground's columns: belly pans, rocks, mats, anything with no soft-ground row of its own
//! (`terrain.md` §6.2 item 3).

mod reduce;
mod rows;
mod touch;

#[cfg(test)]
mod tests;

pub use rows::Rest;
