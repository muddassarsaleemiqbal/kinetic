//! Sensors bolted to bodies in the world (`docs/PLAN.md` §17.6a: "the IMU, GPS and speed sensors read at their mounting
//! point, with real noise, bias and lag"; `docs/design/computers-hardware.md` §4.1).
//!
//! - [`error`]: what a channel makes of a true value: its lag, scale, bias, noise, range and steps.
//! - [`inertial`]: accelerometers and gyroscopes, which feel where on the machine they are.
//! - [`satellite`]: a satellite receiver, its errors by its class, its fix lost under cover.
//! - [`laser`]: a rotating laser's plane, and a receiver that finds it.
//! - [`spun`]: a light aeroplane's gyroscope instruments, wheels in gimbals that lean, drift and topple.
//! - [`pickup`]: a wheel's speed counted from the teeth that pass, blind when it crawls.
//!
//! Nothing here reads the game's state for a program: a sensor's reading is what its wires carry, and computers are given
//! that. Every draw of noise is a function of the sensor's own seed and its sample's number, so a replay and a save go on
//! bit for bit.
//!
//! No Bevy.

pub mod error;
pub mod inertial;
pub mod laser;
pub mod pickup;
pub mod satellite;
pub mod spun;

pub use error::{Channel, Grade};
pub use inertial::{Inertial, Mount, Reading};
pub use laser::{Beam, Finder, Laser};
pub use pickup::Pickup;
pub use satellite::{Class, Fix, Receiver, sky};

#[cfg(test)]
mod tests;
