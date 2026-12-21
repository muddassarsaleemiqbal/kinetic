//! Subsystem level of detail and the statistical world (`docs/design/lod-systems.md`; plan 1.40). This first part is
//! the statistical tier (LOD3, §3): driven vehicles along their routes, each a point on a road's arc length moved by
//! its own longitudinal dynamics (its engine's map, gears, rolling resistance, drag and the road's grade) under a
//! car-following driver, with its fuel, battery charge, engine heat and wear counted as it goes, at 10 Hz staggered
//! over the master clock or skipped through time in long steps.
//!
//! Part of the `lod` group (rank 16): it depends on `kn-units` and `kn-math` alone and no Bevy; the maps it reads are
//! compiled from each vehicle's own engine, shape and hull by the coupling layer.

mod stat;

pub use stat::{Archetype, Driver, EngineMap, Ring, StatAgent, StatWorld, Stranded};

#[cfg(test)]
mod tests;
