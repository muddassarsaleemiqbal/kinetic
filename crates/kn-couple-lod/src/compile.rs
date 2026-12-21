//! Compiling a vehicle's reduced tables from its own models at load time (`lod-systems.md` §2): what the far tiers
//! read in place of the full models, swept from them, never typed in.

mod engine;

pub use engine::{EngineSweep, engine_map};

#[cfg(test)]
mod tests;
