//! The contact seam's terrain side (`terrain.md` §5; plan 1.10): the ground's answer to a wheel's, track shoe's, pad's
//! or foot's [`PatchQuery`](kn_terrain_contact::PatchQuery), and the rut its
//! [`PatchCommit`](kn_terrain_contact::PatchCommit) leaves, as the terrain step's sorted edits.

mod bearing;
mod cover;
mod dug;
mod law;
mod memory;
mod roll;
mod rut;
mod sample;
mod springing;

#[cfg(test)]
mod tests;

pub use bearing::{carries, firm_beside, founded};
pub use cover::snow_ahead;
pub use dug::dug;
pub(crate) use law::bank_laws;
pub use law::{Column, Crossed, bank_law, crossed, lean, virgin_pressure, yields_to};
pub use memory::{
    Ahead, GroundPoint, Virgin, cell_middle, compaction_ahead, ground_ahead, ground_points, pressed_at, pressed_depth,
    remembered, remembered_each, remembered_on, standing, virgin, virgin_of, within_capacity,
};
pub use roll::rolled_edits;
pub use rut::{
    floor_units, one_rut_edit, plane_height, plane_rut_edits, rim_rut_edits, rut_edits, rut_floor, rut_height,
};
pub use sample::{SURFACE_TEMPERATURE, is_rock, sample, soil_left};
pub use springing::{Springing, compaction_springing};
