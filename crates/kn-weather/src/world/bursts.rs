//! Downbursts out of the grid's thunderstorms (`air-water-atmosphere.md` §3.2). A storm ([`super::storms::storm`]) lets one fall
//! about once in a single cell's half hour of life (Byers & Braham 1949), each grid cell taking its share by area, drawn from
//! counter noise as the lightning is. Its strongest wind is log-normal about 11 m/s, half the median difference across the
//! bursts of the 1982 JAWS storms (Wilson et al. 1984); the energy of the storm that feeds it scales that as √E, as the speed of
//! a parcel falling through it goes. The spread, one burst in forty twice the median, is an estimate, and so is the energy the
//! median stands for. A burst moves with the wind it falls into. What it does to the air is `kn-atmo`'s.

use kn_math::{det, noise};
use kn_units::{Meters, MetersPerSecond, Seconds};
use kn_weather_synoptic::Sample;

use super::storms::{STORM_AREA, Scene, storm};

/// The mean time between one storm cell's bursts, s.
const BETWEEN: f64 = 1_800.0;
/// The median burst's strongest wind, m/s, at this convective energy, J/kg, and the draw's spread.
const MEDIAN: f64 = 11.0;
const FED: f64 = 1_200.0;
const SPREAD: f64 = 0.35;
/// How long the weather keeps one, s: as long as `kn-atmo`'s blows.
const LIFE: f64 = 900.0;
/// The noise channels of whether one falls, and how hard; clear of the strokes'.
const FALLS: u64 = 16;
const HARD: u64 = 17;

/// A downburst that fell out of a storm.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Burst {
    /// Where it fell, east and north on the map.
    pub east: Meters,
    /// North on the map.
    pub north: Meters,
    /// When.
    pub born: Seconds,
    /// The strongest wind it blows outward.
    pub peak: MetersPerSecond,
    /// The storm's way over the ground, east and north.
    pub moves: (MetersPerSecond, MetersPerSecond),
}

impl Burst {
    /// Whether it still blows at `now`.
    #[must_use]
    pub fn blows(&self, now: Seconds) -> bool {
        (0.0..LIFE).contains(&(now.value() - self.born.value()))
    }
}

/// The burst one grid cell's weather lets fall in `dt`, if it does.
pub(crate) fn burst(weather: &Sample, scene: &Scene<'_>, dt: Seconds) -> Option<Burst> {
    let _ = storm(weather)?;
    let spacing = scene.spacing.value();
    let chance = dt.value() / BETWEEN * spacing * spacing / STORM_AREA;
    if noise::uniform(scene.seed, scene.cell, scene.second, FALLS) >= chance {
        return None;
    }
    let hard = det::exp(SPREAD * noise::gaussian(scene.seed, scene.cell, scene.second, HARD));
    let fed = det::sqrt(weather.energy.value() / FED);
    let second = u32::try_from(scene.second).map_or_else(|_| f64::from(u32::MAX), f64::from);
    Some(Burst {
        east: scene.centre.0,
        north: scene.centre.1,
        born: Seconds::new(second),
        peak: MetersPerSecond::new(MEDIAN * fed * hard),
        moves: (weather.wind.east, weather.wind.north),
    })
}

#[cfg(test)]
mod tests;
