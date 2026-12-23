//! The one step driver (plan 1.06; `docs/design/consistency.md` §1.3, couple rank 22): each 240 Hz step runs the
//! multibody world and the domains coupled to it in one fixed order ([`Phase`]), which every design had drawn for
//! itself (machines §2.2, air and water §4, terrain §6, traction §5, person §4, computers §5). The domain couples (rank
//! 21) never call each other: what one domain gives another passes through this schedule.
//!
//! This is its skeleton. Today's domains are the networks, coupled through their mechanical ports (`kn-couple`), so
//! [`step`] runs [`Phase::Read`], [`Phase::Networks`], [`Phase::Physics`] and [`Phase::Settle`]; the machines, terrain,
//! traction, air and water, person and computer couples join it at their phases as they land, and the level-of-detail
//! parts (which rate each island and network steps at) in 1j (`docs/design/lod.md` §7). The LOD manager joins it at
//! each 60 Hz frame boundary ([`Levels`], plan 1.37).
//!
//! It also compiles the far tiers' tables from each vehicle's own models at load time ([`engine_map`], [`engine_smoke`], [`aero_polar`],
//! [`hull_table`], [`marine_screw`], [`propeller()`], [`hull_drag`], [`soft_ground`]; plan 1.40), lays the weather's wind along their routes ([`ringed`]), sets a far vehicle down near ([`arrive()`]), and carries a hot-spot's fatigue count across the tiers ([`TieredSpot`]).
//!
//! It depends on `kn-couple`, `kn-physics`, `kn-engine`, `kn-aero-rotor`, `kn-aero-surface`,
//! `kn-hydro`, `kn-fatigue`, `kn-lod-core`,
//! `kn-lod-manager`, `kn-lod-mech`, `kn-lod-systems` and `kn-terrain-soil`, and no Bevy.

mod arrive;
mod blown;
mod compile;
mod domain;
mod fatigue;
mod levels;
mod phase;
mod split;
mod step;

pub use arrive::{arrive, on_straight};
pub use blown::ringed;
pub use compile::{
    EngineSweep, Running, aero_polar, engine_at, engine_map, engine_smoke, hull_drag, hull_table, marine_screw,
    propeller, soft_ground,
};
pub use domain::Domain;
pub use fatigue::TieredSpot;
pub use levels::{Boundary, Levels, LevelsSave};
pub use phase::Phase;
pub use split::Split;
pub use step::step;
