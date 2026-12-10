//! Three-phase AC elements: phasors (RMS, line-to-neutral) on `Network<Complex>`, phase by phase, so unbalance,
//! the neutral and earth are solved as they are, not by symmetrical components.
//!
//! Phasors rotate at the network's electrical frequency ([`kn_net_core::Network::set_frequency`]); reactances follow it
//! (`X = ω L`). Phase A is the reference; B lags it by 120° and C by 240°.
//!
//! Part of the networks layer (plan, section 19.2). It depends only on `kn-net-core`, `kn-net-protection` (the
//! breaker's laws), `kn-units`, `kn-math` and `libm`. No Bevy.

mod breaker;
mod fault;
mod generator;
mod line;
mod load;
mod phase;
mod transformer;

pub use breaker::{Breaker, Trip};
pub use fault::{Fault, FaultKind};
pub use generator::Generator;
pub use line::Line;
pub use load::Load;
use phase::phase;
pub use transformer::Transformer;

#[cfg(test)]
mod tests;
