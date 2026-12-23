//! A route of the statistical world: a road, a railway, a shipping lane or an airway, with what its vehicles move
//! through and the signals that keep trains apart.

use kn_units::{Kelvin, KilogramsPerCubicMeter, Meters};

use super::step::Around;
use super::{Blows, Ring, Soft};

/// A route and what surrounds it.
#[derive(Clone, Debug, PartialEq)]
pub struct Route {
    /// Where it runs.
    pub ring: Ring,
    /// The density of what its vehicles move through: the air's at its height, or a shipping lane's water's.
    pub medium: KilogramsPerCubicMeter,
    /// The temperature its engines are cooled at.
    pub ambient: Kelvin,
    /// A railway's signalled blocks' length: a train stops at the start of a block that another stands in, braking on
    /// the curve that its own comfortable braking draws back from there (`rail.md` §6). `None` where each driver keeps
    /// their own distance.
    pub block: Option<Meters>,
    /// Where it runs over soft ground.
    pub soft: Vec<Soft>,
    /// The wind along it and the current in it: calm and slack where nothing says.
    pub blows: Vec<Blows>,
}

impl Route {
    /// What is around a vehicle on it.
    pub(super) fn around(&self) -> Around<'_> {
        Around {
            ring: &self.ring,
            air: self.medium.value(),
            ambient: self.ambient.value(),
            block: self.block.map(|b| b.value().max(1.0)),
            soft: &self.soft,
            blows: &self.blows,
        }
    }
}
