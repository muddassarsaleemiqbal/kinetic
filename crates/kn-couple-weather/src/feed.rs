//! The weather laid into the terrain once a second (`weather.md` §2, item 2): each loaded fine patch takes the
//! snowpack of the weather cell its centre lies in, and the film on that cell's road ([`crate::roads`]). The terrain's snow is its own after that (a blade
//! clears it, a wheel packs it, the wind drifts it), so where a cell no longer lies as the feed left it, it takes only
//! what the weather's pack did since: the snow that fell, at a fresh density, and the settling, where it is no denser than the
//! pack; and in a thaw it loses as much mass as the pack lost. So a ploughed cell fills as fresh snow falls, and a packed
//! one thaws last. The weather's map runs east and north from its south-west corner; the terrain's x runs east and its z
//! south, so the corner's place on the terrain places the two maps on each other.

use std::collections::BTreeMap;

use kn_terrain::Terrain;
use kn_terrain_world::{CELL, CellPos, FinePatch, PATCH_CELLS, PatchKey, SnowCover};
use kn_units::{Kelvin, KilogramsPerCubicMeter, KilogramsPerSquareMeter, Meters, Seconds};
use kn_weather::WeatherWorld;
use kn_weather::ground::Cover;
use kn_weather_surface::Road;
use kn_weather_surface::snow::fresh_density;

use crate::roads::Roads;

/// Lays the weather's snow and road film into the terrain.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Feed {
    /// The terrain's x and z of the weather map's south-west corner.
    corner: (Meters, Meters),
    /// The roads under the weather.
    roads: Roads,
    /// The pack last laid into each patch.
    laid: BTreeMap<PatchKey, SnowCover>,
}

impl Feed {
    /// A feed for a weather map whose south-west corner lies at the terrain's (`x`, `z`), its roads `road`.
    #[must_use]
    pub fn new(x: Meters, z: Meters, road: Road) -> Self {
        Self { corner: (x, z), roads: Roads::new(road), laid: BTreeMap::new() }
    }

    /// The weather map's (east, north) of the terrain's (`x`, `z`).
    #[must_use]
    pub fn place(&self, x: Meters, z: Meters) -> (Meters, Meters) {
        (Meters::new(x.value() - self.corner.0.value()), Meters::new(self.corner.1.value() - z.value()))
    }

    /// Steps the roads to `now` and lays `weather` as it stands into every loaded patch of `terrain`.
    pub fn lay(&mut self, weather: &WeatherWorld, now: Seconds, terrain: &mut Terrain) {
        self.roads.step(weather, now);
        terrain.lay_weather(|key, patch| {
            let centre = key.origin();
            let half = 0.5 * f64::from(u32::try_from(PATCH_CELLS).unwrap_or(32));
            let x = Meters::new((real(centre.x) + half) * CELL.value());
            let z = Meters::new((real(centre.z) + half) * CELL.value());
            let (east, north) = self.place(x, z);
            if let Some(sample) = weather.weather(east, north) {
                let cover = weather.cover(east, north).unwrap_or_default();
                self.lay_snow(key, patch, &cover, sample.temperature);
            }
            if let Some(film) = self.roads.film(weather, east, north) {
                patch.set_road(film);
            }
        });
    }

    /// Lays one weather cell's snow in `cover`, under air at `air`, into the patch at `key`.
    pub fn lay_snow(&mut self, key: PatchKey, patch: &mut FinePatch, cover: &Cover, air: Kelvin) {
        let pack = SnowCover::new(cover.snow.water, cover.snow.density);
        let before = self.laid.insert(key, pack).unwrap_or_default();
        if pack != before {
            let fresh = fresh_density(air);
            let origin = key.origin();
            for dz in 0..PATCH_CELLS {
                for dx in 0..PATCH_CELLS {
                    let cell = CellPos::new(origin.x + dx, origin.z + dz);
                    let was = patch.snow(cell).unwrap_or_default();
                    patch.set_snow(cell, if was == before { pack } else { weathered(was, (before, pack), fresh) });
                }
            }
        }
    }

    /// The roads under the weather, for what stands on them besides the terrain, such as a bridge.
    pub fn roads(&mut self) -> &mut Roads {
        &mut self.roads
    }

    /// The pack last laid into each patch: what the game saves beside the terrain.
    #[must_use]
    pub fn laid(&self) -> &BTreeMap<PatchKey, SnowCover> {
        &self.laid
    }

    /// Takes back the record [`Self::laid`] gave.
    pub fn restore(&mut self, laid: BTreeMap<PatchKey, SnowCover>) {
        self.laid = laid;
    }
}

/// `was`, a cell's cover that does not lie as the weather's pack does, after that pack went from `before` to `pack`, with
/// snow falling at `fresh`.
fn weathered(was: SnowCover, (before, pack): (SnowCover, SnowCover), fresh: KilogramsPerCubicMeter) -> SnowCover {
    let mass = |c: SnowCover| c.mass().value();
    let gained = mass(pack) - mass(before);
    let cover = |m: f64, depth: f64| {
        let density = if depth > 0.0 { m / depth } else { fresh.value() };
        SnowCover::new(KilogramsPerSquareMeter::new(m), KilogramsPerCubicMeter::new(density))
    };
    if gained < 0.0 {
        let left = (mass(was) + gained).max(0.0);
        return cover(left, left / was.density().value());
    }
    // What the pack's own snow settled to, its new snow lying at its fresh density over it.
    let added = gained / fresh.value();
    let old = before.depth().value();
    let settled = if old > 0.0 { ((pack.depth().value() - added) / old).clamp(0.0, 1.0) } else { 1.0 };
    let share = if was.density().value() <= pack.density().value() { settled } else { 1.0 };
    cover(mass(was) + gained, was.depth().value() * share + added)
}

/// A cell index as a double, exact for any map smaller than 2⁵³ cells.
fn real(index: i64) -> f64 {
    let low = u32::try_from(index.rem_euclid(1 << 31)).unwrap_or(0);
    f64::from(low) + f64::from(i32::try_from(index.div_euclid(1 << 31)).unwrap_or(0)) * 2_147_483_648.0
}

#[cfg(test)]
mod tests;
