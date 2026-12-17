//! A tool's lip cutting the ground as a resisting row (`terrain.md` §6.2 item 1).

mod row;
#[cfg(test)]
mod tests;

pub use row::Cutter;
