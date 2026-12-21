//! The person's input: one compact struct a 240 Hz step, the same from a real keyboard and mouse and from the agent
//! player (`person-physiology-camera.md` §2.3, §2.4).
//!
//! - [`PersonInput`]: the step's keys, mouse motion, wheel and drag.
//! - [`Look`]: where the person looks, turned 1:1 by the mouse.
//! - [`Pace`]: the walking pace the wheel steps through.
//! - [`Intent`]: what the input asks of the body this step.

mod intent;
mod latch;

pub use intent::{Intent, Pace};
pub use latch::{Buttons, Look, PersonInput};

#[cfg(test)]
mod tests;
