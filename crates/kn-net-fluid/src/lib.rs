//! Fluid elements: gauge pressure (Pa, the reference is the atmosphere) and volume flow (m³/s) on `Network<f64>`.
//! Hydraulic oil, fuel and coolant are the same elements with different [`Fluid`]s. Compressed air is the gas domain's
//! own elements, at gauge pressure and mass flow (`gas`).
//!
//! Part of the networks layer (plan, section 19.2). It depends only on `kn-net-core`, `kn-units`, `kn-math` and
//! `libm`. No Bevy.

mod accumulator;
mod burner;
mod compress;
mod counterbalance;
mod cylinder;
mod gas;
mod header;
mod hose;
mod hydrostat;
mod impeller;
mod leak;
mod liquid;
mod master;
mod motor;
mod oil;
mod orifice;
mod pump;
mod reservoir;
mod sectional;
mod sensing;
mod shaft;
mod surge;
mod swash;
mod tank;
mod telescopic;
mod valve;
mod valves;
mod volume;

pub use accumulator::Accumulator;
pub use burner::Burner;
pub use counterbalance::Counterbalance;
pub use cylinder::Cylinder;
pub use gas::{
    AIR, ATMOSPHERE, AirFuse, AirHammer, AirMotor, AirMotorSpec, AirSpring, BellowsSpec, BrakeChamber, Diaphragm,
    Distributor, Dryer, DuplexCheck, Escape, Gas, GasCheck, GasCylinder, Governor, Graduation, HammerSpec,
    LevellingValve, Moisture, Overflow, PilotRelay, Pipe, PistonCompressor, PistonSpec, PowerSpring, ProtectionValve,
    QuickRelease, REFERENCE_DENSITY, REFERENCE_TEMPERATURE, Receiver, Relay, SafetyValve, ScrewCompressor, ScrewSpec,
    SpringBrake, Supply, Treatment, TreatmentSpec, Valve, Walls, condensate, dew_point, mixing_ratio, saturation,
};
pub use header::Header;
pub use hose::Hose;
pub use hydrostat::{Hydrostat, HydrostatSpec};
pub use impeller::Impeller;
pub use leak::Leak;
pub use liquid::{COOLANT, DIESEL, Fluid, HYDRAULIC_OIL};
pub use master::Master;
pub use motor::HydraulicMotor;
pub use oil::{
    AirInOil, BreakerSpec, BurstValve, Cushion, DiscPiston, DiscPistonSpec, DividerSpool, HydraulicHammer, Joystick,
    PilotCheck, PriorityValve, QuickCoupling, Reducer, Shuttle, SpoolCaps, SteeringSpec, SteeringUnit, Unloader,
};
pub use orifice::Orifice;
pub use pump::Pump;
pub use reservoir::Reservoir;
pub use sectional::{SectionalValve, SpoolSolenoid};
pub use sensing::{Compensator, Sensing, SensingPump};
pub use surge::{PipeSpec, Surge, Surged};
pub use swash::{SwashSpec, SwashUnit};
pub use tank::Tank;
pub use telescopic::Telescopic;
pub use valve::DirectionalValve;
pub use valves::{Check, Relief, Thermostat};
pub use volume::Volume;

#[cfg(test)]
mod tests;
