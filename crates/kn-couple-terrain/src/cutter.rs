//! A tool's lip cutting the ground as a resisting row (`terrain.md` §6.2 item 1).

mod lip;
mod row;
#[cfg(test)]
mod tests;

pub(crate) use lip::{centre, f64_of, forward, high, share, strips, under_bank, whole};
pub use row::Cutter;
