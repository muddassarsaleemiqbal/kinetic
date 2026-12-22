//! Thunderstorms in the grid (`weather.md` §6, phase D). A cell whose convective energy passes 400 J/kg while rain
//! falls is part of a storm. Its cloud top rises from 6 km at 400 J/kg to 12 km at 2400 J/kg and above (the tropopause
//! of the mid-latitudes), and its cold cloud is what stands above the 0 °C level, found from the ground's temperature
//! at 6.5 K/km (ISO 2533). Price & Rind give the rate of one storm cell; a grid cell takes its share by area of a 100
//! km² single-cell storm (Byers & Braham 1949 put such cells at 5 to 10 km across). The leader starts 1.5 km above the
//! ground, the base of a summer cumulonimbus.

use kn_units::{Meters, Seconds};
use kn_weather_lightning::{Cell, LightningStrikeEvent, Point, Source, Target, strike};
use kn_weather_synoptic::{Ground, Sample};

/// The convective energy below which no storm forms, J/kg (`weather-precip.md` §3.1).
const THRESHOLD: f64 = 400.0;

/// The area of one storm cell, m².
pub(super) const STORM_AREA: f64 = 1.0e8;

/// The cloud base above the ground, m.
const BASE: f64 = 1_500.0;

/// The thunderstorm in `weather`, if there is one; its heights are above the ground.
#[must_use]
pub fn storm(weather: &Sample) -> Option<Cell> {
    let energy = weather.energy.value();
    if energy <= THRESHOLD || weather.rate.value() <= 0.0 {
        return None;
    }
    let top = 6_000.0 + 6_000.0 * ((energy - THRESHOLD) / 2_000.0).min(1.0);
    let freezing = ((weather.temperature.value() - 273.15) / 0.0065).max(0.0);
    Some(Cell { top: Meters::new(top), cold_depth: Meters::new((top - freezing).max(0.0)) })
}

/// Where a grid cell's storm stands and what it can strike.
pub struct Scene<'a> {
    /// The world's seed.
    pub seed: u64,
    /// The whole second.
    pub second: u64,
    /// The cell's number.
    pub cell: u64,
    /// Its centre, east and north.
    pub centre: (Meters, Meters),
    /// The distance between cell centres.
    pub spacing: Meters,
    /// The tall things on the map.
    pub targets: &'a [Target],
}

/// The strikes one grid cell's weather makes in `dt`.
#[must_use]
pub fn strikes(weather: &Sample, ground: &Ground, scene: &Scene<'_>, dt: Seconds) -> Vec<LightningStrikeEvent> {
    let Some(cell) = storm(weather) else {
        return Vec::new();
    };
    let spacing = scene.spacing.value();
    let share = Seconds::new(dt.value() * spacing * spacing / STORM_AREA);
    let flashes = cell.ground_flashes(share, (scene.seed, scene.second, scene.cell));
    let height = ground.height;
    let source = Source {
        seed: scene.seed,
        step: scene.second,
        cell: scene.cell,
        centre: Point { east: scene.centre.0, north: scene.centre.1, height: height + Meters::new(BASE) },
        radius: Meters::new(spacing / 2.0),
    };
    (0..u64::from(flashes)).map(|flash| strike(&source, flash, scene.targets, |_, _| height)).collect()
}

#[cfg(test)]
mod tests;
