//! The weather's flux into the terrain and its roads (`weather.md` §2, item 2). The terrain steps its puddles with
//! the rain that falls as liquid and the drying rate the road film dries at (Penman, `kn-weather`'s ground). Snow,
//! sleet and hail reach it through the snowpack's depth instead ([`crate::feed`]), and its melt stays in the road film
//! until the run-off is coupled cell by cell. A cell's road film reaches the tyres as the per-patch [`RoadFilm`]: the
//! water standing above the road's texture (Gallaway's film depth, `weather-precip.md` §1), the ice by its density,
//! 917 kg/m³ (Hobbs, *Ice Physics*, 1974), and the road's skin, until the road columns are coupled, at the air's
//! temperature, as the weather's own ground takes it.

use kn_terrain::Weather;
use kn_terrain_world::RoadFilm;
use kn_units::{Kelvin, MetersPerSecond};
use kn_weather::ground::{Cover, Sky, drying};
use kn_weather_surface::Road;
use kn_weather_synoptic::{PrecipKind, Sample};

/// Water's and ice's densities, kg/m³.
const WATER: f64 = 1000.0;
const ICE: f64 = 917.0;

/// 2⁵², where a double's last bit is worth one.
const TWO52: f64 = 4_503_599_627_370_496.0;

/// The rain and drying the terrain's puddles are stepped with under `sample` and `sky`.
#[must_use]
pub fn terrain_weather(sample: &Sample, sky: &Sky) -> Weather {
    let liquid = matches!(sample.kind, PrecipKind::Drizzle | PrecipKind::Rain | PrecipKind::FreezingRain);
    let rain = if liquid { sample.rate.value().max(0.0) / WATER } else { 0.0 };
    Weather {
        rain: MetersPerSecond::new(rain),
        evaporation: MetersPerSecond::new(drying(sample, sky).value() / WATER),
        water_table: None,
        front: None,
    }
}

/// A cell's `cover` on `road` with the air at `air`, as the film the terrain keeps on each patch's hard ground.
#[must_use]
pub fn road_film(cover: &Cover, road: &Road, air: Kelvin) -> RoadFilm {
    RoadFilm {
        water_nm: nanometres(cover.film.above(road).value()),
        ice_nm: nanometres(cover.film.ice.value() / ICE),
        temperature_ck: u16::try_from(whole(air.value() * 100.0)).unwrap_or(u16::MAX),
    }
}

/// A depth in metres as whole nanometres, held to what a `u32` holds (4.29 m).
fn nanometres(metres: f64) -> u32 {
    u32::try_from(whole(metres * 1e9)).unwrap_or(u32::MAX)
}

/// The nearest whole number from 0 to 2⁵² as an integer, read from its bits; anything below gives 0, anything above
/// 2⁵².
pub(crate) fn whole(value: f64) -> u64 {
    let rounded = (value + 0.5).floor().clamp(0.0, TWO52);
    if rounded.is_nan() {
        return 0;
    }
    (rounded + TWO52).to_bits().saturating_sub(TWO52.to_bits())
}

#[cfg(test)]
mod tests;
