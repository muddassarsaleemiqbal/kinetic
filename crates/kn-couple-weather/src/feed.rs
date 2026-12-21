//! The weather laid into the terrain once a second (`weather.md` §2, item 2): each loaded fine patch takes the
//! snowpack's depth and the road film of the weather cell its centre lies in. The terrain's snow is its own after
//! that (a blade clears it, a wheel packs it), so the feed adds only the change in the weather's depth since it last
//! laid that patch, to every cell, never below none: a ploughed cell fills as fresh snow falls, and thaws with the
//! rest. The weather's map runs east and north from its south-west corner; the terrain's x runs east and its z south,
//! so the corner's place on the terrain places the two maps on each other.

use std::collections::BTreeMap;

use kn_terrain::Terrain;
use kn_terrain_world::{CELL, CellPos, FinePatch, PATCH_CELLS, PatchKey};
use kn_units::{Kelvin, Meters};
use kn_weather::WeatherWorld;
use kn_weather::ground::Cover;
use kn_weather_surface::Road;

use crate::terrain::{road_film, whole};

/// Lays the weather's snow and road film into the terrain.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Feed {
    /// The terrain's x and z of the weather map's south-west corner.
    corner: (Meters, Meters),
    /// The road the film lies on.
    road: Road,
    /// The snow depth last laid into each patch, whole millimetres.
    laid: BTreeMap<PatchKey, u16>,
}

impl Feed {
    /// A feed for a weather map whose south-west corner lies at the terrain's (`x`, `z`), its roads `road`.
    #[must_use]
    pub fn new(x: Meters, z: Meters, road: Road) -> Self {
        Self { corner: (x, z), road, laid: BTreeMap::new() }
    }

    /// The weather map's (east, north) of the terrain's (`x`, `z`).
    #[must_use]
    pub fn place(&self, x: Meters, z: Meters) -> (Meters, Meters) {
        (Meters::new(x.value() - self.corner.0.value()), Meters::new(self.corner.1.value() - z.value()))
    }

    /// Lays `weather` as it stands into every loaded patch of `terrain`.
    pub fn lay(&mut self, weather: &WeatherWorld, terrain: &mut Terrain) {
        terrain.lay_weather(|key, patch| {
            let centre = key.origin();
            let half = 0.5 * f64::from(u32::try_from(PATCH_CELLS).unwrap_or(32));
            let x = Meters::new((real(centre.x) + half) * CELL.value());
            let z = Meters::new((real(centre.z) + half) * CELL.value());
            let (east, north) = self.place(x, z);
            if let Some(sample) = weather.weather(east, north) {
                let cover = weather.cover(east, north).unwrap_or_default();
                self.lay_patch(key, patch, &cover, sample.temperature);
            }
        });
    }

    /// Lays one weather cell's `cover`, under air at `air`, into the patch at `key`.
    pub fn lay_patch(&mut self, key: PatchKey, patch: &mut FinePatch, cover: &Cover, air: Kelvin) {
        let depth = u16::try_from(whole(cover.snow.depth().value() * 1000.0)).unwrap_or(u16::MAX);
        let before = self.laid.insert(key, depth).unwrap_or(0);
        let change = i32::from(depth) - i32::from(before);
        if change != 0 {
            let origin = key.origin();
            for dz in 0..PATCH_CELLS {
                for dx in 0..PATCH_CELLS {
                    let cell = CellPos::new(origin.x + dx, origin.z + dz);
                    let now = i32::from(patch.snow_mm(cell).unwrap_or(0)).saturating_add(change);
                    patch.set_snow_mm(cell, u16::try_from(now.clamp(0, i32::from(u16::MAX))).unwrap_or(0));
                }
            }
        }
        patch.set_road(road_film(cover, &self.road, air));
    }

    /// The snow depth last laid into each patch, whole millimetres: what the game saves beside the terrain.
    #[must_use]
    pub fn laid(&self) -> &BTreeMap<PatchKey, u16> {
        &self.laid
    }

    /// Takes back the record [`Self::laid`] gave.
    pub fn restore(&mut self, laid: BTreeMap<PatchKey, u16>) {
        self.laid = laid;
    }
}

/// A cell index as a double, exact for any map smaller than 2⁵³ cells.
fn real(index: i64) -> f64 {
    let low = u32::try_from(index.rem_euclid(1 << 31)).unwrap_or(0);
    f64::from(low) + f64::from(i32::try_from(index.div_euclid(1 << 31)).unwrap_or(0)) * 2_147_483_648.0
}

#[cfg(test)]
mod tests;
