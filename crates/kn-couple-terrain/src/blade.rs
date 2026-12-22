//! A dozer's or grader's blade: its edge cuts the bank, and its pile stays loose terrain shoved ahead of it
//! (`terrain.md` §4.2 B).

mod cast;
mod pile;
mod shove;

#[cfg(test)]
mod tests;

pub use shove::Blade;
