//! Muscular fatigue as the anaerobic work reserve above critical power (`person-physiology-camera.md` §1.1).
//!
//! - [`Capacity`]: critical power and the reserve's size, and how heat lowers the one.
//! - [`Reserve`]: W′ balance by Skiba, Chidnok, Vanhatalo & Jones (2012): drained above critical power, refilled
//!   exponentially below it, quickly only while the person rests.
//! - [`Effects`]: what an emptying reserve does: top speed and strength taper, breathing quickens.

mod effects;
mod reserve;

pub use effects::{Effects, breathing};
pub use reserve::{Capacity, Reserve};

#[cfg(test)]
mod tests;
