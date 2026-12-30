//! The assembled engine (`machines-engines.md` §1 and §3): the spec's parts compiled into one stepped unit.
//!
//! Each step reads the committed crank angle and speed and the plain seams (ambient, coolant, oil), and returns the
//! crank torque in the drive's form `τ = τ₀ − c ω` with a zero-speed hold, the heat to each sink and the block's
//! reaction. Events are found with a lookahead from the committed `(θ, ω)` to `θ + ω Δt`: a cylinder's IVC traps
//! its charge from the manifold, its fuel decision (45° before TDC, ahead of every injection or spark) reads the rack
//! and integrates the cycle on to EVO and through its gas exchange, and the crank-angle kernel then reads the work
//! table at the true angle.

mod alike;
#[cfg(test)]
mod blown;
mod boost;
mod breath;
#[cfg(test)]
mod c9;
mod cam_drive;
#[cfg(test)]
mod cases;
mod condition;
mod cylinder;
#[cfg(test)]
mod faults;
#[cfg(test)]
mod fitted;
mod fuel;
#[cfg(test)]
mod genset;
mod io;
#[cfg(test)]
mod knock;
mod lighting;
#[cfg(test)]
mod lit;
mod recirculate;
mod resting;
#[cfg(test)]
pub(crate) mod rig;
#[cfg(test)]
mod scaling;
mod slow;
#[cfg(test)]
mod slowed;
mod spec;
mod step;
#[cfg(test)]
mod tests;
mod turbo;
mod water;
#[cfg(test)]
mod wet;

pub use boost::Boost;
pub use cam_drive::CamBelt;
pub use condition::Condition;
pub use io::{Books, Inputs, Outputs};
pub use lighting::{Lighting, Plug, Source};
pub use recirculate::Recirculator;
pub use resting::Resting;
pub use slow::{Flap, Release, Slowing};
pub use spec::{EngineSpec, Injection, Spark, Thermal};
pub use step::Engine;
pub use turbo::Shaft;
