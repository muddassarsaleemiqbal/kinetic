//! The terrain facade (`terrain.md` §6.5, §9.1; plan 1.08): one [`Terrain`] that runs the five-phase deterministic
//! step at 240 Hz and the 1 Hz weather tick over the terrain world, and saves and restores with its step count.

mod contact;
mod step;
mod weather;

pub use contact::{
    Ahead, Column, Crossed, GroundPoint, SURFACE_TEMPERATURE, Springing, Virgin, bank_law, carries, cell_middle,
    compaction_ahead, compaction_springing, crossed, dug, firm_beside, floor_units, founded, ground_ahead,
    ground_points, is_rock, lean, one_rut_edit, plane_height, plane_rut_edits, pressed_at, pressed_depth, remembered,
    remembered_each, remembered_on, rim_rut_edits, rolled_edits, rut_edits, rut_floor, rut_height, sample, snow_ahead,
    soil_left, standing, virgin, virgin_of, virgin_pressure, within_capacity, yields_to,
};
pub use kn_terrain_soil as soil;
pub use kn_terrain_world as world;
pub use step::{
    BRING, Commit, Edit, RELAX_EVERY, RELAX_PASSES, STOW, StepReport, Streamed, TRODDEN, Terrain, WEATHER_EVERY,
};
pub use weather::{Front, Shade, Shades, Weather};
