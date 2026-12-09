//! The demos the spawn menu makes, each standing on the ground at a spot, and what they read out.

mod catalogue;
mod loose;
mod readouts;
mod structures;
mod train;

pub(super) use catalogue::{Demo, spawn};
pub(super) use loose::throw;
pub(super) use readouts::{Readouts, before_step, motor_torque, speed};
pub(super) use train::Train;
