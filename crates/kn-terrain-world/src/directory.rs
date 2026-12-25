//! The sorted directory: patches, blocks and tiles walked in ascending key order, so a walk is the same on every machine and no hash
//! table's order ever reaches the simulation (`terrain.md` §6.5).

mod places;
mod sorted;

pub(crate) use places::Key;
pub use sorted::Directory;
