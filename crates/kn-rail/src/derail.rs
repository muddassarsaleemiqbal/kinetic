//! Derailment: the flange climbing its rail, and the rail fastening giving way (`rail.md` §4).
//!
//! - [`climb`]: Nadal's limit (Nadal 1908; Iwnicki, *Handbook of Railway Vehicle Dynamics*, 2006, ch. 10; EN 14363) and
//!   the climb past it, measured in the wheelset's own lateral approach.
//! - [`spread`]: the rail fastening as an elastic–perfectly plastic spring, whose permanent set widens the gauge.

pub mod climb;
pub mod spread;
#[cfg(test)]
mod tests;

pub use climb::{Climb, Flange, nadal};
pub use spread::{DROP, Fastening};
