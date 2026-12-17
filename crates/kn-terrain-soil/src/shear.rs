//! Shear stress against shear displacement under a track or tyre (`terrain.md` §3.2).

mod law;

#[cfg(test)]
mod tests;

pub use law::{brittle, ductile, strength};
