//! The soil a bucket or body carries, as a payload on its rigid body (`terrain.md` §6.3).

mod carried;

#[cfg(test)]
mod tests;

pub use carried::Load;
