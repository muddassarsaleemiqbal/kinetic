//! Three-phase AC elements: phasors (RMS, line-to-neutral) on `Network<Complex>`, phase by phase, so unbalance,
//! the neutral and earth are solved as they are, not by symmetrical components.
//!
//! Phasors rotate at the network's electrical frequency ([`crate::Network::set_frequency`]); reactances follow it
//! (`X = ω L`). Phase A is the reference; B lags it by 120° and C by 240°.

mod breaker;
mod fault;
mod generator;
mod line;
mod load;
mod transformer;

pub use breaker::{Breaker, Trip};
pub use fault::{Fault, FaultKind};
pub use generator::Generator;
pub use line::Line;
pub use load::Load;
pub use transformer::Transformer;

use kn_math::Complex;

/// The phase angles of A, B and C.
pub(crate) fn phase(k: usize) -> Complex {
    let angle = match k {
        0 => 0.0,
        1 => -2.0 * core::f64::consts::FRAC_PI_3,
        _ => 2.0 * core::f64::consts::FRAC_PI_3,
    };
    Complex::polar(1.0, angle)
}
