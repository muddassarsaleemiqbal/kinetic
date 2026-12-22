//! Subsystem level of detail and the statistical world (`docs/design/lod-systems.md`; plan 1.40). This first part is
//! the statistical tier (LOD3, §3): driven vehicles along their routes, each a point on a road's arc length moved by
//! its own longitudinal dynamics (its engine's map, gears, rolling resistance, drag and the road's grade) under a
//! car-following driver, with its fuel, battery charge, engine heat and wear counted as it goes, at 10 Hz staggered
//! over the master clock or skipped through time in long steps. The second is the tables the far tiers read in place of
//! a vehicle's full shape and hull: its aerodynamic polar and its hydrostatics over draft (§2.2). The third is what a
//! far vehicle shows between its coarser tier's steps (§4).
//!
//! Part of the `lod` group (rank 16): it depends on `kn-units` and `kn-math` alone and no Bevy; the maps it reads are
//! compiled from each vehicle's own engine, shape and hull by the coupling layer.

mod stat;
mod table;
mod view;

pub use stat::{Archetype, Drawn, Driver, EngineMap, Ring, StatAgent, StatWorld, Stranded};
pub use table::{AeroPolar, Afloat, HullSlice, HullTable};
pub use view::{Keyframe, Pose, Track};

#[cfg(test)]
mod tests;
