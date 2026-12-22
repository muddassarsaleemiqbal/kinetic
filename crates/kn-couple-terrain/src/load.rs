//! The soil a bucket or body carries, as a payload on its rigid body (`terrain.md` §6.3).

mod bed;
mod carried;

#[cfg(test)]
mod tests;

pub use bed::{BedLoad, Floor};
pub(crate) use carried::Aboard;
pub use carried::Load;
