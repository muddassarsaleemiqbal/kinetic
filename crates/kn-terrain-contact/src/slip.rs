//! A driven contact's slip: the sinkage it digs and the grouser's side shear (`terrain.md` §3.3, §5.3).

mod lyasko;

#[cfg(test)]
mod tests;

pub use lyasko::{EXCAVATION_RATE, SLIP_CAP, excavation_limit, grouser_side_shear, slip_sinkage, slip_sinkage_k};
