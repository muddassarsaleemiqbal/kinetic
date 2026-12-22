//! Downbursts out of the grid's thunderstorms (`air-water-atmosphere.md` §3.2). A storm ([`super::storms::storm`]) lets one fall
//! about once in a single cell's half hour of life (Byers & Braham 1949), each grid cell taking its share by area, drawn from
//! counter noise as the lightning is. Its strongest wind is log-normal about 11 m/s, half the median difference across the
//! bursts of the 1982 JAWS storms (Wilson et al. 1984); the energy of the storm that feeds it scales that as √E, as the speed of
//! a parcel falling through it goes. The spread, one burst in forty twice the median, is an estimate, and so is the energy the
//! median stands for. A burst moves with the wind it falls into. What it does to the air is `kn-atmo`'s.
//!
//! Out of a storm with over 1,200 J/kg (`weather-synoptic.md` §3.4) hail falls with it, in the shaft that drags the air down
//! and while the burst grows, five minutes: about the median fall at one place. The largest stone is the one the storm's
//! updraft could still carry, half a parcel's `√(2 E)` since entrainment and the water's weight halve it (Markowski &
//! Richardson, *Mesoscale Meteorology in Midlatitudes*, 2010, §3.1), by its falling speed ([`falling`]). The shaft's rate is an
//! estimate.

use kn_math::{det, noise};
use kn_units::{JoulesPerKilogram, KilogramsPerSquareMeterSecond, Meters, MetersPerSecond, Seconds};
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
/// The energy past which a storm hails, J/kg.
const HAILS: f64 = 1_200.0;
/// The hail shaft: its radius, m, how long it falls, s, and its rate in the middle at its worst, kg/(m²·s): 60 mm/h.
const SHAFT: (f64, f64, f64) = (500.0, 300.0, 60.0 / 3_600.0);
/// A hailstone's density, kg/m³, and drag coefficient (Heymsfield & Wright 2014, a rough sphere's).
const STONE: (f64, f64) = (900.0, 0.6);
/// Air's density near the ground, kg/m³.
const AIR: f64 = 1.2;
/// Standard gravity, m/s².
const G: f64 = 9.806_65;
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
    /// The largest hailstone that falls with it; none if nought.
    pub hail: Meters,
}

/// The hail falling at one place.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hailfall {
    /// How much, as water.
    pub rate: KilogramsPerSquareMeterSecond,
    /// The largest stones' diameter.
    pub largest: Meters,
}

/// How fast a hailstone of `diameter` falls: where its drag carries its weight, `√(4 ρ g D / (3 ρ_air C_d))`.
#[must_use]
pub fn falling(diameter: Meters) -> MetersPerSecond {
    let (density, drag) = STONE;
    MetersPerSecond::new(det::sqrt(4.0 * density * G * diameter.value().max(0.0) / (3.0 * AIR * drag)))
}

/// The largest stone the updraft of a storm fed by `energy` carries; none out of a weak one.
#[must_use]
pub fn largest(energy: JoulesPerKilogram) -> Meters {
    if energy.value() <= HAILS {
        return Meters::ZERO;
    }
    let up = 0.5 * det::sqrt(2.0 * energy.value());
    let unit = falling(Meters::new(1.0)).value();
    Meters::new((up / unit) * (up / unit))
}

impl Burst {
    /// Whether it still blows at `now`.
    #[must_use]
    pub fn blows(&self, now: Seconds) -> bool {
        (0.0..LIFE).contains(&(now.value() - self.born.value()))
    }

    /// The hail of it at (`east`, `north`) at `now`, growing to its worst halfway through its fall and thinning outward.
    #[must_use]
    pub fn hails(&self, (east, north): (Meters, Meters), now: Seconds) -> Option<Hailfall> {
        let (radius, lasts, most) = SHAFT;
        let age = now.value() - self.born.value();
        if self.hail.value() <= 0.0 || !(0.0..lasts).contains(&age) {
            return None;
        }
        let off = |to: Meters, from: Meters, way: MetersPerSecond| to.value() - from.value() - way.value() * age;
        let (x, y) = (off(east, self.east, self.moves.0), off(north, self.north, self.moves.1));
        let share = det::exp(-(x * x + y * y) / (radius * radius)) * (1.0 - (2.0 * age / lasts - 1.0).abs());
        (share > 1.0e-3)
            .then(|| Hailfall { rate: KilogramsPerSquareMeterSecond::new(most * share), largest: self.hail })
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
        hail: largest(weather.energy),
    })
}

#[cfg(test)]
mod tests;
