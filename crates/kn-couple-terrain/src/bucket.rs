//! A bucket or blade: a lip that cuts the bank through its row, the cells its stroke sweeps as the terrain's sorted
//! cuts, and the soil it carries and pours (`terrain.md` §4.2, §6.2, §6.3, §6.5).

mod dig;
mod mouth;
mod tool;

#[cfg(test)]
mod tests;

pub use tool::Bucket;
