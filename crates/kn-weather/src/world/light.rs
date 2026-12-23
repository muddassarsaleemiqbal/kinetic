//! The light at a place (`weather-radiation.md` §1 to §3): the sun and the moon in the sky, sunlight through the
//! grid's three cloud decks and the sky's longwave. The sun keeps the short year's season by reading its day from the
//! calendar and its hour from the game clock; the moon runs on the game clock day for day, so it waxes and wanes
//! smoothly and stands opposite the sun when full.

use kn_units::{KilogramsPerSquareMeter, Lux, Meters, Radians, Seconds, WattsPerSquareMeter};
use kn_weather_radiation::air::{air_mass, extraterrestrial};
use kn_weather_radiation::clear::{clear_sky, haze_of, linke};
use kn_weather_radiation::cloud::through;
use kn_weather_radiation::moist::vapour;
use kn_weather_radiation::sky::{clear_emissivity, cloud_share, emissivity, longwave};
use kn_weather_radiation::{CloudLayer, Irradiance, Moon, Place, Sun};
use kn_weather_synoptic::climate::DAY;
use kn_weather_synoptic::tower::{Towers, towers};
use kn_weather_synoptic::{Calendar, Sample};

/// The low deck's top, m over the ground (`weather-synoptic.md` §3.2), the lowest its base is, and the least it is thick.
pub(super) const LOW_TOP: f64 = 2_000.0;
const LOWEST: f64 = 150.0;
const THINNEST: f64 = 300.0;

/// A deck's water path when it covers the whole sky, kg/m²: the middle of each deck's range in
/// `weather-synoptic.md` §3.2 (low 50 to 800, middle 30 to 350, high 5 to 60 g/m²).
const DECK_WATER: [f64; 3] = [0.2, 0.1, 0.02];

/// The light at one place and moment.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Light {
    /// The sun.
    pub sun: Sun,
    /// The moon.
    pub moon: Moon,
    /// Sunlight under the clouds.
    pub sunlight: Irradiance,
    /// Moonlight on a level surface, dimmed by the clouds as the sunlight would be.
    pub moonlight: Lux,
    /// Longwave radiation down from the sky.
    pub longwave: WattsPerSquareMeter,
}

/// The clock the sun is read at: the calendar's day of the real year and the game's hour of the day, so the sky keeps
/// the short year's season.
#[must_use]
pub fn sky_clock(calendar: &Calendar, time: Seconds) -> Seconds {
    Seconds::new(calendar.day_of_year(time).floor() * DAY + time.value().rem_euclid(DAY))
}

/// The cloud decks in `weather`, each holding its deck's water path in the share it covers.
pub(super) fn decks(weather: &Sample) -> [CloudLayer; 3] {
    let layer = |k: usize| CloudLayer {
        cover: weather.cloud.get(k).copied().unwrap_or(0.0),
        water: KilogramsPerSquareMeter::new(DECK_WATER.get(k).copied().unwrap_or(0.0)),
    };
    [layer(0), layer(1), layer(2)]
}

/// The towers in `weather`'s low deck, and the height over the ground its base is at: no lower than 150 m, nor less than 300 m under the deck's top.
pub(super) fn towering(weather: &Sample) -> (Meters, Option<Towers>) {
    let lifts = kn_weather_synoptic::moisture::condensation(weather.temperature, weather.humidity);
    let base = Meters::new(lifts.height.value().clamp(LOWEST, LOW_TOP - THINNEST));
    (base, towers(weather, base))
}

/// The light at `time` over a place at `latitude`, `longitude` and `height`, under `weather`.
#[must_use]
pub fn light(
    calendar: &Calendar,
    time: Seconds,
    latitude: Radians,
    longitude: Radians,
    height: Meters,
    weather: &Sample,
) -> Light {
    let place = Place { latitude, longitude, pressure: weather.pressure, temperature: weather.temperature };
    let sun = Sun::at(sky_clock(calendar, time), &place);
    let moon = Moon::at(time, &place);
    let layers = decks(weather);
    let mass = air_mass(sun.zenith, weather.pressure);
    // Damp summer air is hazy, dry winter air clear (`weather-radiation.md` §2.2).
    let haze = haze_of(calendar.season(time));
    let hazy = linke(weather.pressure, weather.temperature, weather.humidity, haze);
    let clear = clear_sky(sun.zenith, mass, height, hazy, extraterrestrial(sun.day_of_year()));
    // The towers over the low deck stand in the sun's way as well.
    let tower = towering(weather).1.map(|t| CloudLayer { cover: t.cover, water: t.water });
    let all: Vec<CloudLayer> = layers.into_iter().chain(tower).collect();
    let sunlight = through(clear, sun.zenith, &all);
    let unit = Irradiance {
        global: WattsPerSquareMeter::new(1.0),
        direct: WattsPerSquareMeter::new(1.0),
        diffuse: WattsPerSquareMeter::new(0.0),
    };
    let dimmed = through(unit, moon.zenith, &layers).global.value().clamp(0.0, 1.0);
    let vapour = vapour(weather.temperature, weather.humidity);
    let sky = emissivity(clear_emissivity(vapour, weather.temperature), cloud_share(&layers));
    Light {
        sun,
        moon,
        sunlight,
        moonlight: Lux::new(moon.illuminance.value() * dimmed),
        longwave: longwave(sky, weather.temperature),
    }
}
