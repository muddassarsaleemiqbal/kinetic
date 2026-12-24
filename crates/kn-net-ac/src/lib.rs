//! Three-phase AC elements: phasors (RMS, line-to-neutral) on `Network<Complex>`, phase by phase, so unbalance,
//! the neutral and earth are solved as they are, not by symmetrical components.
//!
//! Phasors rotate at the network's electrical frequency ([`kn_net_core::Network::set_frequency`]); reactances follow it
//! (`X = ω L`). Phase A is the reference; B lags it by 120° and C by 240°.
//!
//! Part of the networks layer (plan, section 19.2). It depends only on `kn-net-core`, `kn-net-protection` (the
//! breakers' and the residual-current device's laws), `kn-units`, `kn-math` and `libm`. No Bevy.

mod arc;
mod breaker;
mod capacitor;
mod contactor;
mod current_transformer;
mod fallen;
mod fault;
mod generator;
mod injection;
mod inrush;
mod leak;
mod line;
mod load;
mod magnetising;
mod monitor;
mod motor;
mod phase;
mod rcd;
mod rectifier;
mod single_phase;
mod soft_starter;
mod source;
mod surge_protector;
mod touch;
mod transformer;

pub use arc::{Arc, BURNS, Cabinet};
pub use breaker::{Breaker, Trip};
pub use capacitor::CapacitorStar;
pub use contactor::{CLASS_10, Contactor};
pub use current_transformer::CurrentTransformer;
pub use fallen::Fallen;
pub use fault::{Fault, FaultKind};
pub use generator::Generator;
pub use injection::Injection;
pub use inrush::{Inrush, Tips, left};
pub use leak::Leak;
pub use line::Line;
pub use load::Load;
pub use magnetising::{Core, Magnetising};
pub use monitor::InsulationMonitor;
pub use motor::{Cage, FittedMotor, InductionMotor, MotorCircuit, MotorPlate};
use phase::phase;
pub use rcd::ResidualCurrentDevice;
pub use rectifier::Rectifier;
pub use single_phase::{SinglePhaseMotor, Starting, Switch};
pub use soft_starter::SoftStarter;
pub use source::Source;
pub use surge_protector::{Clamped, SurgeProtector};
pub use touch::Touch;
pub use transformer::{Plate, Transformer, VectorGroup};

#[cfg(test)]
mod cost_tests;
#[cfg(test)]
mod earth_tests;
#[cfg(test)]
mod flux_tests;
#[cfg(test)]
mod motor_tests;
#[cfg(test)]
mod starter_tests;
#[cfg(test)]
mod tests;
#[cfg(test)]
mod town_tests;
