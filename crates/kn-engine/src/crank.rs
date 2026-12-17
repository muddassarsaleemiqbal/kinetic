//! The crank-angle kernel (`machines-engines.md` §3.4): each cylinder's own computed cycle drives the crank at its
//! true phase, the step's torque is the angle average over the step, the slider-crank's reciprocating inertia
//! exchanges its kinetic energy with the shaft, and the block takes the reaction and the shaking forces on its mounts.
//! The governor's tone ring reads speed averaged over each firing interval.

mod balance;
mod kernel;
mod sensor;
#[cfg(test)]
mod tests;

pub use balance::{Balance, Wrench};
pub use kernel::{Trace, Traces, i64_to_f64};
pub use sensor::ToothSensor;
