//! Simulation level of detail's shared words (`docs/design/lod.md` §2, §3; plan 1.37): the five tiers an entity can
//! be simulated at ([`SimLod`]), its persistent id ([`SimEntityId`]), the hard pins that hold it at full detail
//! ([`PinMask`]) and the deterministic work-unit budget ([`WorkUnits`]) the manager spends.
//!
//! Part of the `lod` group's foundation (rank 15): it depends on nothing, so the mechanical, network and subsystem
//! LOD crates and the manager can all share it.

mod budget;
mod entity;
mod pin;
mod tier;

pub use budget::{MAX_TRANSITION_WU, PROMOTION_FILL, SIM_BUDGET_WU, TierCosts, WORST_FRAME_WU, WorkUnits};
pub use entity::SimEntityId;
pub use pin::{MAX_PINS, PinKind, PinMask};
pub use tier::SimLod;
