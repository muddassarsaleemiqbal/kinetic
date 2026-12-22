//! What changes a soil from its reference state (`terrain.md` §3.6): moisture, frost, and the peat mat.

mod flooded;
mod frost;
mod moisture;
mod proctor;
mod stick;

#[cfg(test)]
mod tests;

pub use flooded::{buoyant_density, saturated_density, saturated_strength};
pub use frost::{
    LATENT_HEAT_OF_FUSION, MAT_DEPTH, MELTING_POINT, TORN_MAT, WATER_DENSITY, frost_advance, mat_capacity,
};
pub use moisture::{sticks, wetted};
pub use proctor::{Proctor, compacted, packed_strength};
pub use stick::{cling, repose};
