//! The coupling between the machines' crates and the world (`docs/design/machines.md` §2, §6.1):
//!
//! - [`DrivelineLink`]: a driveline's rows, ratio couplings and shaft drives put to a world's hinges (plan 1.17).
//! - [`EngineBlock`]: an engine's block on its mounts, shaken and rocked by its pistons (plan 1.18).
//! - [`intake`]: the air an engine breathes, sampled from `kn-atmo` at its intake's mouth, with the ram it meets.
//! - [`carburettor`]: the ice that petrol's chill grows round a throttle from the air's moisture, and how it chokes it.
//! - [`CarriedTank`]: a tank on a body, its liquid carried and sloshing.
//! - [`grid`]: a pack and a synchronous machine on a network by the Norton handoff, the machine's sensitivity to its own
//!   EMF from the network's factorisation.
//! - [`flow`]: each machine's power balance for the flow view, from the terms its own model computes.
//! - [`MotorHeat`]: a motor heated by its own losses, slower and weaker for it, and burnt out past its insulation.
//! - [`DryClutch`]: a dry clutch's cover, facings and iron: its slip heats, fades and wears it.
//! - [`cooling`]: an engine's cooling as a placed circuit, from its walls to the air, and what overheating does.
//! - [`fuel`]: an engine's fuel system as a placed circuit, from the tank's pick-up to the rail.
//! - [`service`]: its air filter and its oil wearing out, and the harm that does its rings.
//! - [`PtoShaft`]: a tractor's drive shaft to its implement, bent, telescoped and pulled apart by the hitch between them.
//! - [`TankAir`]: the air over a tank's fuel, how it breathes, and the water it leaves.
//! - [`GearOil`]: a transmission's oil, heated by what its parts lose, thinning until its pump cannot hold its pressure.
//! - [`ExhaustLine`]: a diesel's catalysts and soot filter on its machine, burnt clean on fuel from its own tank.
//! - [`lube`]: an engine's lubrication as a placed oil circuit, its gallery's pressure what the bearings run on.
//!
//! It depends on `kn-drivetrain`, `kn-engine`, `kn-storage`, `kn-electric-machine`, `kn-net-ac`, `kn-net-dc`,
//! `kn-net-core`, `kn-net-fluid`, `kn-net-heat`, `kn-aero-duct`, `kn-atmo`, `kn-physics`, `kn-wear`, `kn-math` and
//! `kn-units`; its tests also on `kn-couple`.
//! No Bevy.

pub mod air_tools;
mod block;
pub mod carburettor;
mod carried_tank;
mod clutch;
pub mod cooling;
mod drivetrain_link;
mod exhaust_line;
pub mod flow;
pub mod fuel;
mod gear_oil;
pub mod grid;
mod heat;
pub mod intake;
pub mod lube;
mod pto_shaft;
pub mod service;
pub mod tank_air;

pub use air_tools::{AirStarter, AirWrench};
pub use block::EngineBlock;
pub use carburettor::Carburettor;
pub use carried_tank::CarriedTank;
pub use clutch::{ClutchState, DryClutch, DryClutchSpec};
pub use cooling::{Cooling, CoolingFaults, CoolingInputs, CoolingSpec, Ford};
pub use drivetrain_link::DrivelineLink;
pub use exhaust_line::ExhaustLine;
pub use flow::{EngineMeter, Loss, MachineMeter, PackMeter, PowerBalance};
pub use fuel::{FuelFaults, FuelInputs, FuelSpec, FuelSystem};
pub use gear_oil::{GearOil, GearOilSpec};
pub use grid::{GeneratorLink, PackLink, PackReading, Terminal};
pub use heat::{Heats, MotorHeat};
pub use intake::{IntakeAir, IntakeMouth, intake_air};
pub use lube::{LubeSpec, Lubrication};
pub use pto_shaft::{PtoEnd, PtoShaft, PtoShaftSpec, PtoState};
pub use service::Service;
pub use tank_air::{Outside, TankAir};

#[cfg(test)]
mod tests;
