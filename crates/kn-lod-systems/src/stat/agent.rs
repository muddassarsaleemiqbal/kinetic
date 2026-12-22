//! One statistical vehicle's state (`lod-systems.md` §5's `StatAgentState`): where it is on its route, how fast it
//! goes, and the conserved ledger it carries back to full detail.

use kn_units::{Coulombs, Kelvin, Kilograms, Meters, MetersPerSecond, Radians, Seconds};

/// Why a statistical vehicle has stopped for good, if it has.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum Stranded {
    /// It runs.
    #[default]
    No,
    /// It ran out of fuel and coasted to a stop.
    NoFuel,
    /// It ran out of fuel in the air. A point on an airway cannot glide down, so it waits as it was at that moment to be
    /// brought near and flown.
    Aloft,
}

/// A statistical vehicle.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct StatAgent {
    /// Its persistent id: its phase among the 24 ticks of a 10 Hz step.
    pub id: u32,
    /// Its archetype, an index into its world's.
    pub archetype: u32,
    /// Its lane.
    pub lane: u32,
    /// Its arc length along its route.
    pub at: Meters,
    /// Its speed along the route.
    pub speed: MetersPerSecond,
    /// The fuel it carries.
    pub fuel: Kilograms,
    /// Its battery's charge.
    pub charge: Coulombs,
    /// Its engine's lumped temperature.
    pub engine: Kelvin,
    /// The distance it has run.
    pub odometer: Meters,
    /// The time its engine has run.
    pub hours: Seconds,
    /// Its driven wheels' angle, held in `[0, 2π)`.
    pub wheel: Radians,
    /// The gear it is in, from 0.
    pub gear: u8,
    /// Whether it has stopped for good.
    pub stranded: Stranded,
    /// The master 240 Hz tick its state stands at.
    pub last: u64,
}
