//! Saves (`terrain.md` §2.5): each 1,024 m region as a Zstandard-compressed delta holding only what changed (an
//! untouched region is zero bytes), and the whole terrain state for a full-state save, read back bit for bit.

mod region;
mod rle;
mod state;

#[cfg(test)]
mod tests;

pub use region::{REGION_PATCHES, RegionKey, SaveError};
