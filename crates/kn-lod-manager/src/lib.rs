//! Simulation level of detail's manager (`docs/design/lod.md` §3, §4; plan 1.37): which tier each entity is
//! simulated at, chosen the same way on any machine and any number of threads.
//!
//! - **Priority** ([`priority`]): an integer from the distance in millimetres over Q10 weights for the frustum, size,
//!   work and approach, ordered with the entity's id as the tie-break: a total order.
//! - **Pins** ([`pins()`]): what the player's reach, the flow view, a camera feed, a fault, a near contact and a coupling hold at full detail.
//! - **Bands** ([`bands`]): LOD0/1 at 30 m, LOD1/2 at 70 m, LOD2/3 at 320 m on the priority, each demoting only a
//!   quarter further out and after a dwell of 2, 3 or 5 s, so nothing hovering at an edge thrashes.
//! - **Budget** ([`Manager`]): at most four pinned entities held at LOD0 first; promotions nearest first while the total
//!   stays within 90 % of the saved work-unit cap; past the cap, immediate demotions from the farthest inward.
//! - **Queue** ([`take`]): urgent changes now, promotions within 4,800 work units a frame (an oversized one into an
//!   empty frame), demotions within 1,600.
//! - **Preparation** ([`PrepPool`]): heavy builds off the simulation's threads, each taken up at the tick fixed when it
//!   was asked, in job order, so the simulation sees the same whatever the worker's speed.
//!
//! Part of the `lod` group (rank 17): it depends on `kn-lod-core` and `rayon`, and no Bevy.

pub mod bands;
mod manager;
mod pins;
mod prep;
mod queue;
mod score;

pub use manager::{Evaluation, Inputs, Kept, Manager};
pub use pins::{Feed, Thing, Watch, pins};
pub use prep::{Job, PrepKind, PrepPool};
pub use queue::{Change, DEMOTION_WU, Urgency, take};
pub use score::{Seen, distance, isqrt, priority, weights};

#[cfg(test)]
mod tests;
