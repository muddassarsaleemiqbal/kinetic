//! DC electrical elements: volts and amperes on `Network<f64>`.
//!
//! Part of the networks layer (plan, section 19.2). It depends only on `kn-net-core`, `kn-net-protection` (the
//! fuse's law), `kn-units`, `kn-math` and `libm`. No Bevy.

mod battery;
mod cable;
mod chopper;
mod diode;
mod fuse;
mod lamp;
mod motor;
mod relay;
mod resistor;

pub use battery::Battery;
pub use cable::Cable;
pub use chopper::Chopper;
pub use diode::Diode;
pub use fuse::Fuse;
pub use lamp::Lamp;
pub use motor::DcMotor;
pub use relay::Relay;
pub use resistor::{Resistor, Switch};

#[cfg(test)]
mod tests;
