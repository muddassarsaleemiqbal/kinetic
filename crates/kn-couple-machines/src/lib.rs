//! The coupling between the machines' crates and the world (`docs/design/machines.md` §2, §6.1):
//!
//! - [`DrivelineLink`]: a driveline's rows, ratio couplings and shaft drives put to a world's hinges (plan 1.17).
//! - [`intake`]: the air an engine breathes, sampled from `kn-atmo` at its intake's mouth, with the ram it meets.
//!
//! It depends on `kn-drivetrain`, `kn-engine`, `kn-atmo`, `kn-physics`, `kn-math` and `kn-units`; its tests also on
//! `kn-net-fluid`, `kn-net-core` and `kn-couple`, for MECH-07's winch. No Bevy.

mod drivetrain_link;
pub mod intake;

pub use drivetrain_link::DrivelineLink;
pub use intake::{IntakeAir, IntakeMouth, intake_air};

#[cfg(test)]
mod tests;
