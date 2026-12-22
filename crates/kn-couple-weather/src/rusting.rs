//! What the weather and the sea's wind do to a part left out in them (`damage-wear-wear-faults.md` §3,
//! `weather-precip.md` §4): the air it rusts in, the salt the wind carries off the sea, the road's spray, and the rain and
//! the sun on its dirt and its paint ([`kn_corrosion::Grime`]).
//!
//! **The sea's salt** settles as `S u₁₀³ e^(−d / 5 km)`, `d` the way upwind to the first open water, so a wind off the land
//! brings none. `S` = 0.63 mg/(m²·d) of chloride for each (m/s)³ (chosen: a steady 6 m/s on the shore gives 137
//! mg/(m²·d), ISO 9223's S2, with which its dose-response makes mild damp air the C4 the design gives the coast).
//!
//! **A road's spray.** The tyres throw a film of `w` up at the car that drives in it: a 0.2 m tread at 1 mm lifts 0.2 kg a
//! metre, of which about 2 % reaches the 8 m² under it (chosen), so each square metre has `5·10⁻⁴ w` a metre driven, with
//! the road's salt in it.

use kn_corrosion::{Air, Grime, TOWN, Water};
use kn_math::{DVec3, det};
use kn_units::{KilogramsPerSquareMeter, KilogramsPerSquareMeterSecond, Meters, Seconds, WattsPerSquareMeter};
use kn_weather::WeatherWorld;
use kn_weather_surface::Film;
use kn_weather_synoptic::{Grid, PrecipKind};

/// The chloride the wind lands at the water's edge, kg/(m²·s) for each (m/s)³, and how far inland it falls by e, m.
const SURF: f64 = 0.63 * 1e-6 / 86_400.0;
const REACH: f64 = 5_000.0;
/// How far upwind the sea is looked for, in reaches: over it under 0.3 % arrives.
const FAR: f64 = 6.0;
/// What of a road's film reaches each square metre of an underbody for each metre driven, 1/m.
const THROWN: f64 = 5e-4;
/// The chloride in common salt by weight.
const CHLORIDE: f64 = 35.45 / 58.44;
/// The ultraviolet (295 to 385 nm) in sunlight, a share of its heat.
const ULTRAVIOLET: f64 = 0.045;

/// The chloride that `wind` (10 m, world axes) lands at `at` (east and north on the map of `grid`) from the sea upwind; the
/// sea lies all round the map.
#[must_use]
pub fn sea_salt(grid: &Grid, at: (Meters, Meters), wind: DVec3) -> KilogramsPerSquareMeterSecond {
    let flat = DVec3::new(wind.x, 0.0, wind.z);
    let speed = flat.length();
    let along = flat.normalize_or(DVec3::ZERO);
    let step = 0.5 * grid.spacing().value().max(1.0);
    let mut run = 0.0;
    while speed > 0.0 && run <= FAR * REACH {
        // North is −z.
        let (east, north) = (at.0.value() - along.x * run, at.1.value() + along.z * run);
        if grid.ground(Meters::new(east), Meters::new(north)).is_none_or(|ground| ground.coast.value() <= 0.0) {
            return KilogramsPerSquareMeterSecond::new(SURF * speed * speed * speed * det::exp(-run / REACH));
        }
        run += step;
    }
    KilogramsPerSquareMeterSecond::new(0.0)
}

/// The air a bare surface rusts in at `at`, out in `weather`: as damp as the air, or wet where rain or dew lies on the
/// ground there, with a town's sulphur and the sea's salt.
#[must_use]
pub fn open_air(weather: &WeatherWorld, at: (Meters, Meters)) -> Option<Air> {
    let (sample, cover) = (weather.weather(at.0, at.1)?, weather.cover(at.0, at.1)?);
    let wind = DVec3::new(sample.wind.east.value(), 0.0, -sample.wind.north.value());
    Some(Air {
        temperature: sample.temperature,
        humidity: if cover.film.water.value() > 0.0 { 1.0 } else { sample.humidity },
        sulphur: TOWN,
        salt: sea_salt(weather.grid(), at, wind),
    })
}

/// What a car driving `driven` metres through a road's `film` throws on each square metre of its underbody.
#[must_use]
pub fn road_spray(film: &Film, driven: Meters) -> Water {
    let (water, salt) = (film.water.value(), film.salt.value());
    let wet = water + salt;
    Water {
        amount: KilogramsPerSquareMeter::new(THROWN * driven.value().max(0.0) * wet),
        salt: if water > 0.0 { salt / wet } else { 0.0 },
        silt: 0.0,
    }
}

/// `dt` of the `weather` at `at` passes over an outside surface at `now`: the rain washes it, the sea's wind salts it, and
/// the sun fades it.
pub fn weathered(grime: &mut Grime, weather: &WeatherWorld, at: (Meters, Meters), now: Seconds, dt: Seconds) {
    let (Some(sample), Some(air)) = (weather.weather(at.0, at.1), open_air(weather, at)) else { return };
    grime.salted(KilogramsPerSquareMeter::new(air.salt.value() * dt.value() / CHLORIDE));
    if sample.kind == PrecipKind::Rain {
        let amount = KilogramsPerSquareMeter::new(sample.rate.value() * dt.value());
        grime.wet(&Water { amount, salt: 0.0, silt: 0.0 });
    }
    let height = weather.height(at.0, at.1).unwrap_or(Meters::new(0.0));
    if let Some(light) = weather.light(now, at.0, at.1, height) {
        grime.sunned(WattsPerSquareMeter::new(ULTRAVIOLET * light.sunlight.global.value()), dt);
    }
}

#[cfg(test)]
mod tests;
