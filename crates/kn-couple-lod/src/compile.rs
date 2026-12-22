//! Compiling a vehicle's reduced tables from its own models at load time (`lod-systems.md` §2): what the far tiers
//! read in place of the full models, swept from them, never typed in.

mod engine;
mod field;
mod screw;
mod shape;
mod smoke;

pub use engine::{EngineSweep, Running, engine_at, engine_map};
pub use field::soft_ground;
pub use screw::{hull_drag, marine_screw, propeller};
pub use shape::{aero_polar, hull_table};
pub use smoke::engine_smoke;

#[cfg(test)]
mod tests;
