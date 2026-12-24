//! Streaming (`terrain.md` §2.5): a quiet region's fine patches and loose blocks are put away as its compressed
//! delta and their buffers freed, and brought back exactly when a machine comes near. The ledger counts a put-away
//! region's soil from what it held when it was put away, so the totals never change.

mod packed;
mod shelf;

#[cfg(test)]
mod tests;

pub(crate) use packed::compress;
pub use shelf::Stowed;
