//! The damage-and-wear monster scenes DW1–DW6 (`damage-wear.md` §5; plan 1.29), each timed against its damage-and-wear
//! budget (§5.2) and hashed on one thread and ten (§6). Each is crews in one shared world ([`Scene`]).
//!
//! - DW5 ([`dw5`]): ten fires under loaded steel frames, hoses and battery racks, fought a minute in.

pub mod bench;
mod budget;
mod crew;
mod fires;

pub use budget::{DamageBudget, DamageKind};
pub use crew::{Count, Crew, DamageSplit, GRAVITY, PER_FRAME, STEPS, Scene, Step};
pub use fires::{Fires, dw5};
