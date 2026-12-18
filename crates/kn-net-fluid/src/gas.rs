//! The gas domain ([`kn_net_core::Domain::Pneumatic`]): compressed air in receivers, valves and lines, its potential
//! the gauge pressure (Pa, the reference the atmosphere) and its flow the mass flow (kg/s), so mass is conserved at
//! every node however the gas is squeezed. The gas is ideal, `p = ρ R T` with absolute pressures (Beater, *Pneumatic
//! Drives*, Springer 2007, ch. 2).

mod air;
mod distributor;
mod orifice;
mod pipe;
mod receiver;
mod relay;
mod supply;
mod valve;

pub use air::{AIR, ATMOSPHERE, Gas, REFERENCE_DENSITY, REFERENCE_TEMPERATURE};
pub use distributor::{Distributor, Graduation};
pub use pipe::Pipe;
pub use receiver::{Receiver, Walls};
pub use relay::Relay;
pub use supply::Supply;
pub use valve::Valve;
