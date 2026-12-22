//! One statistical vehicle's state (`lod-systems.md` §5's `StatAgentState`): where it is on its route, how fast it
//! goes, and the conserved ledger it carries back to full detail.

use super::Puff;
use kn_units::{
    Coulombs, CubicMeters, CubicMetersPerSecond, Joules, Kelvin, Kilograms, Meters, MetersPerSecond, Radians, Seconds,
    SquareMeters,
};

/// Why a statistical vehicle has stopped for good, if it has.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum Stranded {
    /// It runs.
    #[default]
    No,
    /// It ran out of fuel and coasted to a stop.
    NoFuel,
    /// Its battery ran flat with an alternator that no longer carries its load, and its engine died with it.
    NoCharge,
    /// Its coolant boiled, and its driver stopped it.
    Overheated,
    /// Its wheels dug into soft ground that lets them push with less than it holds them back, and its driver gave up.
    Bogged,
    /// Its engine stopped in the air. A point on an airway cannot glide down, so it waits as it was at that moment to be
    /// brought near and flown.
    Aloft,
    /// More water came into its hull than it can float with, and it went down where it was.
    Foundered,
}

impl Stranded {
    /// Whether it is out of everyone's way: in the air, or on the bottom.
    pub(super) const fn gone(self) -> bool {
        matches!(self, Self::Aloft | Self::Foundered)
    }
}

/// A hole in a hull under the water.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Breach {
    /// How big it is.
    pub area: SquareMeters,
    /// How far its middle is under the waterline.
    pub under: Meters,
}

/// A sharp-edged hole's discharge coefficient, as `kn-flood` has its openings' (0.6).
const DISCHARGE: f64 = 0.6;

impl Breach {
    /// What comes in through it: Torricelli's `C_d A √(2 g h)`, against no water inside it yet.
    #[must_use]
    pub fn floods(&self) -> CubicMetersPerSecond {
        let fall = 2.0 * 9.806_65 * self.under.value().max(0.0);
        CubicMetersPerSecond::new(DISCHARGE * self.area.value().max(0.0) * libm::sqrt(fall))
    }
}

/// What a vehicle's running has done to what wears on it: its near twin's own laws of wear turn it into tread and lining
/// (`kn_tyre::thermal::Tread::loss`, `kn_wear::Pad`), so a far truck comes back as worn as it drove.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Rubbed {
    /// Its tyres' sliding work in their treads, all of them, J.
    pub treads: Joules,
    /// Its brakes' work, all of them, J.
    pub brakes: Joules,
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
    /// What it has rubbed away.
    #[serde(default)]
    pub rubbed: Rubbed,
    /// Its turbocharger and its smoke, where its archetype has a [`super::SmokeMap`].
    #[serde(default)]
    pub puff: Puff,
    /// Its driven wheels' angle, held in `[0, 2π)`.
    pub wheel: Radians,
    /// The gear it is in, from 0.
    pub gear: u8,
    /// The hole in its hull.
    #[serde(default)]
    pub breach: Breach,
    /// The water that has come in.
    #[serde(default)]
    pub flooded: CubicMeters,
    /// Whether it has stopped for good.
    pub stranded: Stranded,
    /// The master 240 Hz tick its state stands at.
    pub last: u64,
}
