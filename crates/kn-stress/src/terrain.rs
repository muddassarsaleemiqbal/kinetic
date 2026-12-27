//! The terrain's monster scenes T1–T6 (`terrain.md` §7; plan 1.10): a multibody world and the terrain stepped
//! together at 240 Hz through the coupling (`kn-couple-terrain`), by rigs built in code with ideal drives until the
//! machines of 1e exist. Each is timed against its terrain-only budget (§7.2, the Phase 1c gate: every terrain phase
//! of a frame, reading the ground, the tools' rows, the commits, relaxation, caving, parcels and the weather, and not
//! the multibody solve), keeps the soil's ledger exact, and steps the same on one thread or ten.

pub mod bench;
pub mod benches;
mod budget;
pub(crate) mod dozer;
pub(crate) mod drawn;
mod dusty;
pub(crate) mod everything;
pub(crate) mod halved;
pub mod harrow;
pub(crate) mod hauler;
pub mod keep;
pub(crate) mod mud;
mod quarry;
pub(crate) mod roads;
pub mod roller;
mod site;
mod spade;
pub(crate) mod steering;
pub(crate) mod tillage;
pub(crate) mod trench;
mod wells;

pub use budget::{TerrainBudget, TerrainKind};
pub use halved::Halved;
pub(crate) use site::far;
pub use site::{Machine, Site, SiteSplit, Trace, Works};
pub use wells::{Pump, Wells};
