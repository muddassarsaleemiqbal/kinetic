//! Subsystem level of detail and the statistical world (`docs/design/lod-systems.md`; plan 1.40). This first part is
//! the statistical tier (LOD3, §3): driven vehicles, trains, ships and aircraft along their routes, each a point on
//! its way's arc length moved by its own longitudinal dynamics (its engine's map through gears, motors or a screw,
//! what holds it back and its way's grade) under a car-following driver or a railway's signals, with its fuel, battery charge, engine heat and wear counted as it goes, at 10 Hz staggered
//! over the master clock or skipped through time in long steps. The second is the tables the far tiers read in place of
//! a vehicle's full shape and hull: its aerodynamic polar and its hydrostatics over draft (§2.2). The third is what a
//! far vehicle shows between its coarser tier's steps (§4).
//!
//! Part of the `lod` group (rank 16): it depends on `kn-units` and `kn-math` alone and no Bevy; the maps it reads are
//! compiled from each vehicle's own engine, shape and hull by the coupling layer.

mod stat;
mod table;
mod view;

pub use stat::{
    Against, Archetype, Blows, Breach, Built, Drawn, Drive, Driver, EngineMap, Gives, HullDrag, Limits, Puff, Ring,
    Route, Rubbed, Screw, SmokeMap, Soft, StatAgent, StatWorld, Stranded, Treads,
};
pub use table::{AeroPolar, Afloat, HullSlice, HullTable};
pub use view::{Keyframe, Pose, Track};

#[cfg(test)]
mod tests;
