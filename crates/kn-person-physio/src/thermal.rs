//! Cold and heat in the open, in a cab and in water (`person-physiology-camera.md` §1.2).
//!
//! - [`Surroundings`]: the air (or water) around the body, its radiant temperature, the air's speed and humidity.
//! - [`Clothing`]: the insulation worn, cut by 45 % when soaked.
//! - [`Wet`]: the rain or the water that soaks it.
//! - [`TwoNode`]: Gagge, Stolwijk & Nishi's (1971) two-node model of core and skin with ASHRAE's regulation
//!   (ASHRAE Handbook — Fundamentals, ch. 9): vasomotion, sweating and shivering.
//! - [`body_area`]: the DuBois body surface area.
//! - [`wbgt`]: ISO 7243's wet-bulb globe temperature from its three readings.

mod environment;
mod globe;
mod two_node;
mod wet;

pub use environment::{Clothing, Medium, Surroundings, body_area, wbgt};
pub use two_node::{COLD_SKIN, Exchange, TwoNode};
pub(crate) use wet::VAPOUR;
pub use wet::Wet;

#[cfg(test)]
mod tests;
