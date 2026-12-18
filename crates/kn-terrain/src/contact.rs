//! The contact seam's terrain side (`terrain.md` §5; plan 1.10): the ground's answer to a wheel's, track shoe's, pad's
//! or foot's [`PatchQuery`](kn_terrain_contact::PatchQuery), and the rut its
//! [`PatchCommit`](kn_terrain_contact::PatchCommit) leaves, as the terrain step's sorted edits.

mod law;
mod rut;
mod sample;

#[cfg(test)]
mod tests;

pub use law::bank_law;
pub use rut::{rim_rut_edits, rut_edits, rut_floor, rut_height};
pub use sample::{SURFACE_TEMPERATURE, sample};
