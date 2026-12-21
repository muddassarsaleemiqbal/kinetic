//! The person world's schedule (`person.md` §2.1, §6's phase 5): each 240 Hz step latches every person's input and
//! turns their look; every eighth step ticks the crowd; every 240th steps each person's physiology one second. All
//! from the integer step count, in `PersonId` order.
//!
//! - [`PersonWorld`]: the people and the crowd, and the schedule.
//! - [`Snapshot`]: what the renderer and the sound read, never written back.

mod people;
mod snapshot;

pub use people::{PersonId, PersonWorld};
pub use snapshot::{CrowdInstance, PersonView, Snapshot};

#[cfg(test)]
mod tests;
