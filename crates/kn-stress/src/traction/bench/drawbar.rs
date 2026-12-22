//! Bench 4: a four-wheel-drive tractor's drawbar test as OECD Code 2 runs it (`tyres-tracks-rail.md` §5.1, VH-04; §8.2):
//! straight on at 5 km/h on concrete or on a pressed field of loam while a loading car behind it pulls back ever
//! harder, its slip read against its pull. Its tyres can be let down from 1.6 bar to 0.8, which on soil sinks them
//! less and lets them pull more.
//!
//! The bench's other half, the plough lane, is C4's tractor on one strip ([`crate::traction::plough`]).

mod run;
mod tractor;

#[cfg(test)]
mod tests;

pub use run::{Drawbar, Field, Mark, Reading};
