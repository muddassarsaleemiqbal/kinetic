//! Soil mechanics for the terrain (`docs/design/terrain.md` §3; plan 1.07): the eight deformable soil kinds and
//! their published parameters, the exact mass ledger in 625 µg ticks, Bekker–Reece pressure–sinkage with Wong's
//! unloading and reloading, Janosi–Hanamoto and Wong–Preston-Thomas shear, Terzaghi–Vesić bearing capacity, Culmann
//! slope stability, and the moisture and frost that change them.
//!
//! The crate is pure laws and data: no world, no grid and no Bevy (`terrain` group, rank 10). The terrain world
//! (`kn-terrain-world`) keeps each cell's state; the contact patches (`kn-terrain-contact`) and the coupling
//! (`kn-couple-terrain`) ask these laws for pressures and strengths.
//!
//! Bekker's moduli have fractional dimensions (`k_c` in N/m^(n+1), `k_φ` in N/m^(n+2)), and the reloading slope's
//! growth `A_u` is in N/m⁴, which no `kn-units` type can carry; they are plain SI numbers, named and documented as such.
//! Every pressure, length, angle and density the laws take or give is typed.

mod bearing;
mod debris;
mod grit;
mod ledger;
mod shear;
mod sinkage;
mod soil;
mod stability;
mod state;

pub use bearing::{Factors, Footing, Founded, Shape, capacity, factors, local_shear};
pub use debris::{Debris, Runs};
pub use grit::grit;
pub use ledger::{Ledger, TICK, ticks_in};
pub use shear::{brittle, ductile, strength};
pub use sinkage::{Bekker, Plate, REFERENCE_WIDTH, Reload, Rut, compaction_resistance};
pub use soil::{Elastic, Reference, RigidSurface, SoilKind, SoilParams, TABLE_2_3};
pub use stability::{
    Balance, Bank, Circle, Hillside, Holds, Slice, Slip, Turn, culmann_height, flooded_crack, tension_crack_depth,
};
pub use state::{
    Condition, LATENT_HEAT_OF_FUSION, MAT_DEPTH, MELTING_POINT, Proctor, SoilWater, TOPSOIL, TORN_MAT, WATER_DENSITY,
    buoyant_density, cling, compacted, conductivity, damp_hold, footing_strength, front_advance, frost_advance,
    frozen_cohesion, mat_capacity, packed_modulus, packed_sinkage, packed_strength, repose, saturated_density, scours,
    sticks, wet_strength, wetted,
};
