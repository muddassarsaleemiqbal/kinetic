//! DC electrical elements: volts and amperes on `Network<f64>`, among them the brushed DC machines and the vehicle
//! alternator (plan 1.15).
//!
//! Part of the networks layer (plan, section 19.2). It depends only on `kn-net-core`, `kn-net-protection` (the
//! fuse's law), `kn-net-control` (what a controller decides), `kn-units`, `kn-math` and `libm`. No Bevy.

mod alternator;
mod battery;
mod cable;
mod chopper;
mod contacts;
mod diode;
mod fast_charger;
mod fuse;
mod insulated;
mod lamp;
mod lifting_magnet;
mod logic_unit;
mod machine;
mod motor;
mod panel;
mod reactive;
mod reel;
mod relay;
mod resistor;
mod solenoid;
mod tracker;

pub use alternator::{Alternator, DiodeFault, Ripple};
pub use battery::Battery;
pub use cable::Cable;
pub use chopper::Chopper;
pub use contacts::{Plug, PlugSpec, SlipRing};
pub use diode::Diode;
pub use fast_charger::{FastCharger, Rating, Request, Stage, Trouble};
pub use fuse::Fuse;
pub use insulated::{Insulated, WireSpec};
pub use lamp::Lamp;
pub use lifting_magnet::{LiftingMagnet, LiftingMagnetSpec};
pub use logic_unit::{LogicUnit, TimeRelay};
pub use machine::{DcMachine, Field, Saturation};
pub use motor::DcMotor;
pub use panel::{Panel, PanelSpec};
pub use reactive::{Capacitor, Inductor};
pub use reel::{Reel, ReelSpec, Reeled};
pub use relay::Relay;
pub use resistor::{Resistor, Switch};
pub use solenoid::{Solenoid, SolenoidSpec};
pub use tracker::{Inverter, Tracker};

#[cfg(test)]
mod tests;
