//! The demos the spawn menu makes, each standing on the ground at a spot, and what they read out.

mod catalogue;
mod failure;
mod hitch;
mod loose;
mod ramps;
mod readouts;
mod structures;
mod tables;
mod train;
mod yard;

pub(super) use catalogue::{Demo, spawn};
pub(super) use failure::{Feeder, feed};
pub(super) use loose::throw;
pub(super) use readouts::{Readouts, motor_torque, speed};
pub(super) use tables::{Table, snap};
pub(super) use train::Train;
pub(super) use yard::{Yard, work};
