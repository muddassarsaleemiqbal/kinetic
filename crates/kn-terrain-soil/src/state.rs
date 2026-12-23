//! What changes a soil from its reference state (`terrain.md` §3.6): moisture, frost, and the peat mat.

mod condition;
mod flooded;
mod freeze;
mod frost;
mod moisture;
mod proctor;
mod stick;
mod water;

#[cfg(test)]
mod tests;

pub use condition::Condition;
pub use flooded::{buoyant_density, saturated_density};
pub use freeze::{conductivity, frozen_cohesion};
pub use frost::{
    LATENT_HEAT_OF_FUSION, MAT_DEPTH, MELTING_POINT, TORN_MAT, WATER_DENSITY, front_advance, frost_advance,
    mat_capacity,
};
pub use moisture::{sticks, wet_strength, wetted};
pub use proctor::{Proctor, compacted, footing_strength, packed_modulus, packed_sinkage, packed_strength};
pub use stick::{cling, repose, scours};
pub use water::{SoilWater, TOPSOIL, damp_hold};
