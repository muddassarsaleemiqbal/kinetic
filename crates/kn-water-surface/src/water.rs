//! One query for the water at a point (`air-water-hydro.md` §2.3): lakes, river reaches, the ocean with its tide and
//! current, and the terrain's puddles, merged in that order of precedence. The caller's coupler fills the ground
//! elevation and the terrain's puddle depth under the point; this crate never reads the terrain.

mod flood;
mod lake;
mod river;
mod tide;

pub use lake::Lake;
pub use river::{Plain, Reach, Station, manning};
pub use tide::Tide;

use kn_math::DVec3;
use kn_units::{KilogramsPerCubicMeter, Meters, Seconds};

use crate::ocean::OceanFrame;

/// Sea water's density, kg/m³ (§2.3).
pub const SEA_WATER: f64 = 1025.0;
/// Fresh water's density, kg/m³ (§2.3).
pub const FRESH_WATER: f64 = 999.0;

/// What kind of water is at a point.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WaterKind {
    /// No water.
    Dry,
    /// The terrain's surface film.
    Puddle,
    /// A river reach.
    River,
    /// A lake or reservoir.
    Lake,
    /// The sea.
    Ocean,
}

/// A region's water, read by every query.
#[derive(Clone, Copy, Debug)]
pub struct Water<'a> {
    /// The mean sea level, before the tide.
    pub sea_level: Meters,
    /// The astronomical tide.
    pub tide: Tide,
    /// The ocean's surface fields at the query's time, if the region has sea.
    pub ocean: Option<&'a OceanFrame>,
    /// The regional current, m/s (horizontal).
    pub current: DVec3,
    /// Lakes and reservoirs.
    pub lakes: &'a [Lake],
    /// River reaches.
    pub rivers: &'a [Reach],
}

/// A point to sample, with what the caller's coupler read of the terrain under it.
#[derive(Clone, Copy, Debug)]
pub struct WaterQuery {
    /// World position (y up); only x and z place the query.
    pub pos: DVec3,
    /// Ground or sea-bed elevation under the point.
    pub ground_y: Meters,
    /// The terrain's puddle depth there.
    pub puddle: Meters,
}

/// The water at a point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WaterSample {
    /// The free surface's elevation (the ground's where dry).
    pub surface_y: Meters,
    /// The water column's depth, zero where dry.
    pub depth: Meters,
    /// The surface's upward unit normal.
    pub normal: DVec3,
    /// The water's velocity at the surface, m/s.
    pub velocity: DVec3,
    /// The water's vertical acceleration at the surface, m/s².
    pub lift: f64,
    /// Its density.
    pub density: KilogramsPerCubicMeter,
    /// What it is.
    pub kind: WaterKind,
}

/// The water at `query` at time `now` (the ocean frame must be the one for `now`).
#[must_use]
pub fn sample_water(water: &Water<'_>, query: &WaterQuery, now: Seconds) -> WaterSample {
    let (x, z, ground) = (query.pos.x, query.pos.z, query.ground_y.value());
    let fresh = |surface: f64, velocity: DVec3, kind: WaterKind| WaterSample {
        surface_y: Meters::new(surface),
        depth: Meters::new(kn_math::det::max(surface - ground, 0.0)),
        normal: DVec3::Y,
        velocity,
        lift: 0.0,
        density: KilogramsPerCubicMeter::new(FRESH_WATER),
        kind,
    };
    if let Some(lake) = water.lakes.iter().find(|l| l.contains(x, z) && l.surface.value() > ground) {
        return fresh(lake.surface.value(), DVec3::ZERO, WaterKind::Lake);
    }
    if let Some((surface, velocity)) = water.rivers.iter().find_map(|r| r.at(x, z).filter(|&(s, _)| s > ground)) {
        return fresh(surface, velocity, WaterKind::River);
    }
    let mean = water.sea_level.value() + water.tide.level(now).value();
    if mean > ground {
        let wave = water.ocean.map(|o| o.surface(x, z));
        let (height, motion, lift) = wave.map_or((0.0, DVec3::ZERO, 0.0), |w| (w.height, w.velocity, w.lift));
        let surface = mean + height;
        return WaterSample {
            surface_y: Meters::new(surface),
            depth: Meters::new(kn_math::det::max(surface - ground, 0.0)),
            normal: water.ocean.map_or(DVec3::Y, |o| o.normal(x, z)),
            velocity: motion + water.current,
            lift,
            density: KilogramsPerCubicMeter::new(SEA_WATER),
            kind: WaterKind::Ocean,
        };
    }
    if query.puddle.value() > 0.0 {
        return fresh(ground + query.puddle.value(), DVec3::ZERO, WaterKind::Puddle);
    }
    WaterSample { density: KilogramsPerCubicMeter::ZERO, ..fresh(ground, DVec3::ZERO, WaterKind::Dry) }
}

#[cfg(test)]
mod tests;
