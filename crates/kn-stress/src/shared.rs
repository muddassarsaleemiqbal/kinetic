//! **G1, the shared normal frame** (`docs/design/consistency.md` §3.1): one inland site where every system runs in one
//! multibody world, each system's share of the frame measured against its row of the frame's budget.
//!
//! The designs' own monster scenes each load one system fully and may spend the whole frame on it. G1 is the frame the
//! game must hold with all of them at once, so it is built from the same crews at the counts that section sets:
//!
//! - **ten vehicles at full detail** ([`vehicles`]): C1's pickups round a lane of asphalt, gravel, mud and snow; field
//!   tractors and loaders with their engines, gearboxes and tyres working loam; and one tracked machine, C2's
//!   excavator, digging T1's trench. Each has the wind on its panels ([`windage`]) and a pickup's electrics
//!   ([`electrics`]);
//! - **the player and six workers** walking their lanes in full bodies, and a town's crowd at its coarser levels;
//! - **the town's grid** of 5,000 buses, and **the weather** over the whole island: its rain on the ground, its
//!   lightning on the lines, its wind on the vehicles ([`sky`]);
//! - **running water**: the storm's, standing round the dig at the start and running into the cut ([`runoff`]);
//! - **damage and wear**: ten working vehicles wearing, a crane and an excavator fatiguing, a fire under a steel frame;
//! - **the level-of-detail manager** over all of it and a thousand statistical vehicles on a ring road ([`tiers`]).
//!
//! The domains' crews are the ones their own scenes are made of, stepped round one world ([`Shared::step`]).
//! Computers, the flow view and the career have rows in the budget and nothing built yet: [`Row::built`] says which, so a reader sees what the frame still has to make room for.

mod bench;
pub(crate) mod electrics;
mod frame;
mod keep;
mod people;
mod rows;
mod runoff;
mod sky;
mod tiers;
mod vehicles;
pub(crate) mod windage;

pub use bench::{Measured, determinism, measure};
pub use frame::Shared;
pub use keep::round_trip;
pub use rows::{Row, Rows, WHOLE};
pub use tiers::Held;
pub(crate) use tiers::kind as traffic_kind;
pub(crate) use vehicles::field_machine;

#[cfg(test)]
mod tests;
