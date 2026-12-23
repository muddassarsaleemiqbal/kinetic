//! One query for the water at a point (`air-water-hydro.md` §2.3): lakes, river reaches, the ocean with its tide and
//! current, and the terrain's puddles, merged in that order of precedence. The caller's coupler fills the ground
//! elevation and the terrain's puddle depth under the point; this crate never reads the terrain.

mod coast;
mod flood;
mod inlet;
mod lake;
mod river;
mod tide;

pub use coast::{Coast, drift};
pub use inlet::Inlet;
pub use lake::Lake;
pub use river::{Plain, Reach, Station, manning};
pub use tide::{M2_PERIOD, S2_PERIOD, Tide};

use kn_math::DVec3;
use kn_units::{KilogramsPerCubicMeter, Meters, Seconds};

use crate::ocean::{Bed, OceanFrame, Surface};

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
    /// The regional current, m/s (horizontal): the open sea's, where a coast shapes it.
    pub current: DVec3,
    /// The coast that shapes its currents, if they change along it.
    pub coast: Option<&'a Coast>,
    /// The mouths of its harbours and estuaries, the tide streaming through them.
    pub inlets: &'a [Inlet],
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
    /// The way the ground rises there, along x and z, over a wave's length or so, which the sea turns to; none where that is
    /// not known.
    pub rises: [f64; 2],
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
    /// The share of a sea's waves that are breaking there, 0 to 1: surf.
    pub broken: f64,
}

impl Water<'_> {
    /// The still surface of the lake, river or sea over ground `ground` high at `(x, z)` at `now`: the sea's on its tide and
    /// its set-up, without its waves. `None` where there is none over it.
    #[must_use]
    pub fn still(&self, (x, z): (f64, f64), ground: Meters, now: Seconds) -> Option<Meters> {
        let over = |surface: f64| (surface > ground.value()).then(|| Meters::new(surface));
        let lake = self.lakes.iter().find(|l| l.contains(x, z)).and_then(|l| over(l.surface.value()));
        let river = || self.rivers.iter().find_map(|r| r.at(x, z).and_then(|(surface, _)| over(surface)));
        let sea = || {
            let mean = self.sea_level.value() + self.tide.level(now).value();
            let setup = self.ocean.map_or(0.0, |o| o.setup(Meters::new(mean - ground.value())).value());
            over(mean + setup)
        };
        lake.or_else(river).or_else(sea)
    }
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
        broken: 0.0,
    };
    if let Some(lake) = water.lakes.iter().find(|l| l.contains(x, z) && l.surface.value() > ground) {
        return fresh(lake.surface.value(), DVec3::ZERO, WaterKind::Lake);
    }
    if let Some((surface, velocity)) = water.rivers.iter().find_map(|r| r.at(x, z).filter(|&(s, _)| s > ground)) {
        return fresh(surface, velocity, WaterKind::River);
    }
    let mean = water.sea_level.value() + water.tide.level(now).value();
    let still = Bed { depth: Meters::new(mean - ground), rises: query.rises };
    if mean + water.ocean.map_or(0.0, |o| o.setup(still).value()) > ground {
        let calm = Surface { height: 0.0, velocity: DVec3::ZERO, lift: 0.0, broken: 0.0 };
        let wave = water.ocean.map_or(calm, |o| o.over(x, z, still));
        let surface = mean + wave.height;
        return WaterSample {
            surface_y: Meters::new(surface),
            depth: Meters::new(kn_math::det::max(surface - ground, 0.0)),
            normal: water.ocean.map_or(DVec3::Y, |o| o.normal_over(x, z, still)),
            velocity: wave.velocity + regional(water, (x, z), now) + stream(water, (x, z), now),
            lift: wave.lift,
            density: KilogramsPerCubicMeter::new(SEA_WATER),
            kind: WaterKind::Ocean,
            broken: wave.broken,
        };
    }
    if query.puddle.value() > 0.0 {
        return fresh(ground + query.puddle.value(), DVec3::ZERO, WaterKind::Puddle);
    }
    WaterSample { density: KilogramsPerCubicMeter::ZERO, ..fresh(ground, DVec3::ZERO, WaterKind::Dry) }
}

/// The region's own current at (`x`, `z`): the coast's, with the tide running along it, or an even one.
fn regional(water: &Water<'_>, at: (f64, f64), now: Seconds) -> DVec3 {
    water.coast.map_or(water.current, |coast| coast.current(at, water.tide.rate(now), water.current))
}

/// The tide's stream at (`x`, `z`): the strongest of the region's mouths there.
fn stream(water: &Water<'_>, at: (f64, f64), now: Seconds) -> DVec3 {
    if water.inlets.is_empty() {
        return DVec3::ZERO;
    }
    let (level, rate) = (water.tide.level(now), water.tide.rate(now));
    let through = water.inlets.iter().map(|inlet| inlet.stream(at, level, rate));
    through.fold(DVec3::ZERO, |most, v| if v.length_squared() > most.length_squared() { v } else { most })
}

#[cfg(test)]
mod tests;
