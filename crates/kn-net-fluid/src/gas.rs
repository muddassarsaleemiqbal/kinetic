//! The gas domain ([`kn_net_core::Domain::Pneumatic`]): compressed air in receivers, valves and lines, its potential
//! the gauge pressure (Pa, the reference the atmosphere) and its flow the mass flow (kg/s), so mass is conserved at
//! every node however the gas is squeezed. The gas is ideal, `p = ρ R T` with absolute pressures (Beater, *Pneumatic
//! Drives*, Springer 2007, ch. 2).

mod air;
mod bellows;
mod chamber;
mod cylinder;
mod distributor;
mod dryer;
mod escape;
mod governor;
mod hammer;
mod moisture;
mod orifice;
mod pipe;
mod piston;
mod protection;
mod receiver;
mod relay;
mod release;
mod safety;
mod screw;
mod space;
mod spring_brake;
mod supply;
mod treatment;
mod valve;
mod vane;

pub use air::{AIR, ATMOSPHERE, Gas, REFERENCE_DENSITY, REFERENCE_TEMPERATURE};
pub use bellows::{AirSpring, BellowsSpec, DuplexCheck, LevellingValve};
pub use chamber::{BrakeChamber, Diaphragm};
pub use cylinder::GasCylinder;
pub use distributor::{Distributor, Graduation};
pub use dryer::Dryer;
pub use escape::{AirFuse, Escape};
pub use governor::Governor;
pub use hammer::{AirHammer, HammerSpec};
pub use moisture::{Moisture, dew_point, mixing_ratio, saturation};
pub use pipe::Pipe;
pub use piston::{PistonCompressor, PistonSpec};
pub use protection::{Overflow, ProtectionValve};
pub use receiver::{Receiver, Walls};
pub use relay::Relay;
pub use release::{GasCheck, PilotRelay, QuickRelease};
pub use safety::SafetyValve;
pub use screw::{ScrewCompressor, ScrewSpec};
pub use spring_brake::{PowerSpring, SpringBrake};
pub use supply::Supply;
pub use treatment::{Treatment, TreatmentSpec, condensate};
pub use valve::Valve;
pub use vane::{AirMotor, AirMotorSpec};
