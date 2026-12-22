//! Compiling a vehicle's reduced tables from its own models at load time (`lod-systems.md` §2): what the far tiers
//! read in place of the full models, swept from them, never typed in.

mod engine;
mod shape;

pub use engine::{EngineSweep, Running, engine_at, engine_map};
pub use shape::{aero_polar, hull_table};

#[cfg(test)]
mod tests;
