//! What changes a soil from its reference state (`terrain.md` §3.6): moisture, frost, and the peat mat.

mod frost;
mod moisture;
mod proctor;
mod stick;

#[cfg(test)]
mod tests;

pub use frost::{LATENT_HEAT_OF_FUSION, MELTING_POINT, WATER_DENSITY, frost_advance, mat_capacity};
pub use moisture::{sticks, wetted};
pub use proctor::{Proctor, compacted, packed_strength};
pub use stick::{cling, repose};
