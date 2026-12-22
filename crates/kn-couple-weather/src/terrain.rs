//! The weather's flux into the terrain and its roads (`weather.md` §2, item 2). The terrain steps its puddles with
//! the rain that falls as liquid and the drying rate the road film dries at (Penman, `kn-weather`'s ground), and its frost goes by the temperature of bare ground under that sky. Snow,
//! sleet and hail reach it through the snowpack's depth instead ([`crate::feed`]), and its melt runs over the roads.
//! A road's surface ([`crate::roads`]) reaches the tyres as the per-patch [`RoadFilm`]: the water standing above the
//! road's texture (Gallaway's film depth, `weather-precip.md` §1), the ice by its density, 917 kg/m³ (Hobbs, *Ice
//! Physics*, 1974), and the skin's own temperature. Under a roof ([`kn_terrain_world::Roof`]) and in its shadow the ground
//! gets what gets past it ([`ground_weather`]).

use kn_math::det;
use kn_terrain::{Shade, Shades, Weather};
use kn_terrain_world::RoadFilm;
use kn_units::{Kelvin, Meters, MetersPerSecond, Seconds, WattsPerSquareMeter};
use kn_weather::WeatherWorld;
use kn_weather::ground::{Sky, bare_skin, drying};
use kn_weather_surface::Road;
use kn_weather_synoptic::{PrecipKind, Sample};

use crate::roads::Surface;

/// Water's and ice's densities, kg/m³.
const WATER: f64 = 1000.0;
const ICE: f64 = 917.0;

/// How fast a raindrop and a snowflake fall, m/s: a 2 mm drop's (Gunn and Kinzer 1949) and a flake's
/// ([`crate::screen`]).
const RAIN_FALLS: f64 = 6.5;
pub(crate) const SNOW_FALLS: f64 = 1.2;
/// The Stefan–Boltzmann constant, W/(m²·K⁴).
const STEFAN: f64 = 5.670_374_419e-8;
/// The sun's lowest stand that a roof's shadow is followed at, radians from straight up: 5.7° over the horizon, its shadow
/// ten times as long as it is high.
const LOWEST: f64 = 1.47;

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
        skin: Some(bare_skin(sample, sky)),
        shades: Shades::default(),
    }
}

/// [`terrain_weather`] at (`east`, `north`) under `weather` at `now`, and what it is under and beside a roof there: rain
/// driven by the wind at the drops' own fall, no sun and no open sky under it, and the sky's own light in its shadow.
#[must_use]
pub fn ground_weather(weather: &WeatherWorld, now: Seconds, (east, north): (Meters, Meters)) -> Option<Weather> {
    let sample = weather.weather(east, north)?;
    let light = weather.light(now, east, north, Meters::new(0.0))?;
    let open = terrain_weather(&sample, &weather.sky(now));
    let shade = |sunlight: WattsPerSquareMeter, longwave: WattsPerSquareMeter| {
        let sky = Sky { sunlight, longwave };
        Shade {
            evaporation: MetersPerSecond::new(drying(&sample, &sky).value() / WATER),
            skin: Some(bare_skin(&sample, &sky)),
        }
    };
    let zenith = light.sun.zenith.value();
    let slope = det::sin(zenith) / det::cos(zenith);
    let toward = light.sun.azimuth.value();
    let shades = Shades {
        rain: drift(&sample, RAIN_FALLS),
        light: (zenith < LOWEST).then(|| [-slope * det::sin(toward), slope * det::cos(toward)]),
        roofed: shade(WattsPerSquareMeter::new(0.0), roofed(sample.temperature)),
        shaded: shade(light.sunlight.diffuse, light.longwave),
    };
    Some(Weather { shades, ..open })
}

/// The longwave down from a roof at the air's own temperature: a black body's, as wood, concrete and painted steel nearly
/// are.
pub(crate) fn roofed(air: Kelvin) -> WattsPerSquareMeter {
    WattsPerSquareMeter::new(STEFAN * air.value() * air.value() * air.value() * air.value())
}

/// How far `sample`'s wind drives what falls at `falls`, m/s, in the terrain's x and z for each metre down.
pub(crate) fn drift(sample: &Sample, falls: f64) -> [f64; 2] {
    [sample.wind.east.value() / falls, -sample.wind.north.value() / falls]
}

/// A road's `surface`, draining as `road`, as the film the terrain keeps on each patch's hard ground. Hoarfrost is ice
/// there: a wheel crushes it flat.
#[must_use]
pub fn road_film(surface: &Surface, road: &Road) -> RoadFilm {
    let film = surface.film();
    RoadFilm {
        water_nm: nanometres(film.above(road).value()),
        ice_nm: nanometres((film.ice + surface.frost()).value() / ICE),
        temperature_ck: u16::try_from(whole(surface.temperature().value() * 100.0)).unwrap_or(u16::MAX),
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
