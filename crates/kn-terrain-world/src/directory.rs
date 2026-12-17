//! The sorted directory: patches, blocks and tiles kept in ascending key order in a flat list, so walking it is the
//! same on every machine and no hash map's order ever reaches the simulation (`terrain.md` §6.5).

mod sorted;

pub use sorted::Directory;
