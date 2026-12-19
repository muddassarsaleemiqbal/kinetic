//! The damage-and-wear monster scenes DW1–DW6 (`damage-wear.md` §5; plan 1.29), each timed against its damage-and-wear
//! budget (§5.2) and hashed on one thread and ten (§6). Each is crews in one shared world ([`Scene`]).
//!
//! - DW2 ([`dw2`]): a hundred cars piling up in four lanes, their crush zones folding in series, glass, radiators,
//!   fuses and bonnets.
//! - DW3 ([`dw3`]): forty cranes and excavators, their hot-spots, bearings, hoses, filters and paint over a year.
//! - DW4 ([`dw4`]): a hundred vehicles on a hill road, their brakes fading and their parts wearing, leaking and
//!   faulting.
//! - DW5 ([`dw5`]): ten fires under loaded steel frames, hoses and battery racks, fought a minute in.

pub mod bench;
mod budget;
mod cranes;
mod crew;
mod fires;
mod fleet;
mod pileup;
mod supply;

pub use budget::{DamageBudget, DamageKind};
pub use cranes::{Cranes, YEAR, dw3};
pub use crew::{Count, Crew, DamageSplit, GRAVITY, PER_FRAME, STEPS, Scene, Step};
pub use fires::{Fires, dw5};
pub use fleet::{Fleet, dw4};
pub use pileup::{PileUp, dw2};
pub use supply::Supply;
