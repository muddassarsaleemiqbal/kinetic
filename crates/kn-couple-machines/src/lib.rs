//! The coupling between the machines' crates and the world (`docs/design/machines.md` §2, §6.1):
//!
//! - [`DrivelineLink`]: a driveline's rows, ratio couplings and shaft drives put to a world's hinges (plan 1.17).
//! - [`EngineBlock`]: an engine's block on its mounts, shaken and rocked by its pistons (plan 1.18).
//! - [`intake`]: the air an engine breathes, sampled from `kn-atmo` at its intake's mouth, with the ram it meets.
//! - [`carburettor`]: the ice that petrol's chill grows round a throttle from the air's moisture, and how it chokes it.
//! - [`grid`]: a pack and a synchronous machine on a network by the Norton handoff, the machine's sensitivity to its own
//!   EMF from the network's factorisation.
//! - [`flow`]: each machine's power balance for the flow view, from the terms its own model computes.
//! - [`MotorHeat`]: a motor heated by its own losses, slower and weaker for it, and burnt out past its insulation.
//! - [`DryClutch`]: a dry clutch's cover, facings and iron: its slip heats, fades and wears it.
//! - [`lube`]: an engine's lubrication as a placed oil circuit, its gallery's pressure what the bearings run on.
//!
//! It depends on `kn-drivetrain`, `kn-engine`, `kn-storage`, `kn-electric-machine`, `kn-net-ac`, `kn-net-core`, `kn-net-fluid`,
//! `kn-wear`, `kn-atmo`, `kn-physics`, `kn-math` and `kn-units`; its tests also on `kn-net-dc` and `kn-couple`.
//! No Bevy.

mod block;
pub mod carburettor;
mod clutch;
mod drivetrain_link;
pub mod flow;
pub mod grid;
mod heat;
pub mod intake;
pub mod lube;

pub use block::EngineBlock;
pub use carburettor::Carburettor;
pub use clutch::{ClutchState, DryClutch, DryClutchSpec};
pub use drivetrain_link::DrivelineLink;
pub use flow::{EngineMeter, Loss, MachineMeter, PackMeter, PowerBalance};
pub use grid::{GeneratorLink, PackLink, PackReading, Terminal};
pub use heat::{Heats, MotorHeat};
pub use intake::{IntakeAir, IntakeMouth, intake_air};
pub use lube::{LubeSpec, Lubrication};

#[cfg(test)]
mod tests;
