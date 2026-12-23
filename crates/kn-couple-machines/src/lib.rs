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
//! - [`AirCooled`]: an air-cooled engine's fins, and the fan on its flywheel.
//! - [`fuel`]: an engine's fuel system as a placed circuit, from the tank's pick-up to the rail.
//! - [`service`]: its air filter and its oil wearing out, and the harm that does its rings.
//! - [`PtoShaft`]: a tractor's drive shaft to its implement, bent, telescoped and pulled apart by the hitch between them.
//! - [`WaterJet`]: a jet's push back on its nozzle's body, and on what it lands on.
//! - [`Mirror`]: a mirror's head that shakes on its arm, in the wind's eddies and on a shaken cab.
//! - [`TankAir`]: the air over a tank's fuel, how it breathes, and the water it leaves.
//! - [`GearOil`]: a transmission's oil, heated by what its parts lose, thinning until its pump cannot hold its pressure.
//! - [`hand_tools`]: a hydraulic jack and a spanner on a nut, each worked by its lever.
//! - [`Booster`]: a brake booster on the engine's vacuum, which goes hard once the engine has stopped.
//! - [`ExhaustLine`]: a diesel's catalysts and soot filter on its machine, burnt clean on fuel from its own tank.
//! - [`DefTank`]: the urea water its SCR catalyst is dosed with, which freezes, and without which its engine is held back.
//! - [`EngineRoom`]: a diesel's cooling, oil, fuel, air filter and exhaust line together, carried by its machine.
//! - [`lube`]: an engine's lubrication as a placed oil circuit, its gallery's pressure what the bearings run on.
//!
//! It depends on `kn-drivetrain`, `kn-engine`, `kn-storage`, `kn-electric-machine`, `kn-net-ac`, `kn-net-dc`,
//! `kn-net-core`, `kn-net-fluid`, `kn-net-heat`, `kn-aero-duct`, `kn-atmo`, `kn-physics`, `kn-wear`, `kn-math` and
//! `kn-units`; its tests also on `kn-couple`.
//! No Bevy.

mod air_cooled;
pub mod air_tools;
mod block;
mod booster;
pub mod carburettor;
mod carried_tank;
mod clutch;
pub mod cooling;
mod def_tank;
mod drivetrain_link;
mod engine_room;
mod exhaust_line;
mod flex_hose;
pub mod flow;
pub mod fuel;
mod fuel_heater;
mod gear_oil;
pub mod grid;
pub mod hand_tools;
mod heat;
mod hydraulic_oil;
pub mod intake;
mod jump;
mod load_limiter;
pub mod lube;
pub mod mirror;
mod nozzle;
mod pack_box;
mod pto_shaft;
mod raw_water;
pub mod service;
pub mod tank_air;
mod water_jet;
mod weigher;
mod windlass;

mod ups;
mod wet_air;

pub use air_cooled::{AirCooled, AirCooledFaults, AirCooledSpec};
pub use air_tools::{AirStarter, AirWrench};
pub use block::EngineBlock;
pub use booster::{Booster, BoosterSpec, Push};
pub use carburettor::Carburettor;
pub use carried_tank::CarriedTank;
pub use clutch::{ClutchState, DryClutch, DryClutchSpec};
pub use cooling::{Cooling, CoolingFaults, CoolingInputs, CoolingSpec, Ford};
pub use def_tank::DefTank;
pub use drivetrain_link::DrivelineLink;
pub use engine_room::{EngineRoom, EngineWreck, Surroundings};
pub use exhaust_line::ExhaustLine;
pub use flex_hose::{FlexHose, FlexHoseSpec};
pub use flow::{EngineMeter, Loss, MachineMeter, PackMeter, PowerBalance};
pub use fuel::{FuelFaults, FuelInputs, FuelSpec, FuelSystem};
pub use fuel_heater::{Firing, FuelHeater, FuelHeaterSpec, HeaterFault, HeaterInputs, HeaterOut};
pub use gear_oil::{GearOil, GearOilSpec};
pub use grid::{GeneratorLink, PackLink, PackReading, Terminal};
pub use heat::{Heats, MotorHeat};
pub use hydraulic_oil::{Cooler, Grade, HydraulicOil, HydraulicOilSpec};
pub use intake::{IntakeAir, IntakeMouth, intake_air};
pub use jump::{Clipped, LeadSpec, Leads, reach, strikes};
pub use load_limiter::{Asks, Limiter, Rating, Ruled, Stance};
pub use lube::{LubeSpec, Lubrication};
pub use mirror::Mirror;
pub use nozzle::{Neck, Nozzle, NozzleSpec, Pouring};
pub use pack_box::PackBox;
pub use pto_shaft::{PtoEnd, PtoShaft, PtoShaftSpec, PtoState};
pub use raw_water::{RawWater, RawWaterSpec, SkinFitting};
pub use service::Service;
pub use tank_air::{Outside, TankAir};
pub use water_jet::{Thrown, WaterJet};

pub use ups::{Ups, UpsReading, UpsSpec, UpsState};
pub use weigher::{Weigher, WeigherSpec, Weighing};
pub use wet_air::{Crossed, WetAir};
pub use windlass::{Heave, Windlass, WindlassSpec, Wound};

#[cfg(test)]
mod tests;
