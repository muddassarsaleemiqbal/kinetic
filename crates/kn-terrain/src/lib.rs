//! The terrain facade (`terrain.md` §6.5, §9.1; plan 1.08): one [`Terrain`] that runs the five-phase deterministic
//! step at 240 Hz and the 1 Hz weather tick over the terrain world, and saves and restores with its step count.

mod contact;
mod step;
mod weather;

pub use contact::{
    GroundPoint, SURFACE_TEMPERATURE, Virgin, bank_law, capacity_at, compaction_ahead, firm_beside, ground_ahead,
    ground_points, plane_height, plane_rut_edits, pressed_depth, remembered, remembered_each, remembered_on,
    rim_rut_edits, rut_edits, rut_floor, rut_height, sample, standing, virgin, within_capacity,
};
pub use kn_terrain_soil as soil;
pub use kn_terrain_world as world;
pub use step::{BRING, Commit, Edit, RELAX_EVERY, RELAX_PASSES, STOW, StepReport, Streamed, Terrain, WEATHER_EVERY};
pub use weather::{Front, Weather};
