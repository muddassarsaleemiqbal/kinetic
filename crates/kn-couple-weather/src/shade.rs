//! What stands in the shadow of a wall, a tree or a building in the weather (`weather-radiation.md` §2.4): the slope of the sun's light, which the terrain's
//! [`Caster`]s are tried against, and a road beside one ([`Beside`]).

use kn_math::det;
use kn_terrain_world::Caster;
use kn_units::{Kelvin, KilogramsPerSquareMeterSecond, Meters, Seconds, WattsPerSquareMeter};
use kn_weather::{Light, WeatherWorld};
use kn_weather_radiation::ground::{Column, Surroundings};
use kn_weather_surface::{Film, Road};

use crate::roads::{SUBGRADE, Surface};
use crate::terrain::roofed;

/// The sun's lowest stand that a shadow is followed at, radians from straight up: 5.7° over the horizon, a shadow
/// ten times as long as what throws it is high.
const LOWEST: f64 = 1.47;

/// How far the sun's light goes in the terrain's x and z for each metre down; none at night and none too low to follow.
#[must_use]
pub fn slope(light: &Light) -> Option<[f64; 2]> {
    let zenith = light.sun.zenith.value();
    let slope = det::sin(zenith) / det::cos(zenith);
    let toward = light.sun.azimuth.value();
    (zenith < LOWEST).then(|| [-slope * det::sin(toward), slope * det::cos(toward)])
}

/// A road beside something that keeps the sun off it for some of the day, and some of the sky always.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Beside {
    /// The road's surface at the origin.
    pub surface: Surface,
    /// What stands beside it, and the share of the sky that it leaves the road.
    caster: Caster,
    sky: f64,
}

impl Beside {
    /// A road at (`east`, `north`) beside `caster`, which stands round the origin where the road is and leaves it `sky` of the sky, draining as `road`, stood under the weather there for two days up to `now`.
    #[must_use]
    pub fn new(
        weather: &WeatherWorld,
        now: Seconds,
        (east, north): (Meters, Meters),
        road: &Road,
        (caster, sky): (Caster, f64),
    ) -> Self {
        let air = weather.weather(east, north).map_or(Kelvin::STANDARD_AMBIENT, |sample| sample.temperature);
        let deep = weather.subsoil(now, east, north, SUBGRADE).unwrap_or(air);
        let film = weather.cover(east, north).unwrap_or_default().film;
        let mut beside = Self { surface: Surface::new(Column::road(deep), Film::default()), caster, sky };
        beside.surface.soak(weather, now, (east, north), &film, road, |then, around| {
            behind(weather, then, (east, north), (&caster, sky), around)
        });
        beside
    }

    /// `dt` to `now` under the weather at (`east`, `north`), draining as `road`.
    pub fn step(
        &mut self,
        weather: &WeatherWorld,
        (now, dt): (Seconds, Seconds),
        (east, north): (Meters, Meters),
        road: &Road,
    ) {
        let Some(around) = weather.around(now, east, north) else { return };
        let melting: KilogramsPerSquareMeterSecond = weather.cover(east, north).unwrap_or_default().melting;
        let around = behind(weather, now, (east, north), (&self.caster, self.sky), around);
        self.surface.step(road, dt, &around, melting);
    }
}

/// `around` at `now` as the road behind `caster` stands in it, what stands in the rest of its sky as warm as the air.
fn behind(
    weather: &WeatherWorld,
    now: Seconds,
    (east, north): (Meters, Meters),
    (caster, sky): (&Caster, f64),
    around: Surroundings,
) -> Surroundings {
    let Some(light) = weather.light(now, east, north, weather.height(east, north).unwrap_or(Meters::ZERO)) else {
        return around;
    };
    let lit = slope(&light).map_or(0.0, |s| caster.passes([0.0; 3], s));
    let diffuse = light.sunlight.diffuse.value();
    let beam = (light.sunlight.global.value() - diffuse).max(0.0);
    let longwave = sky * light.longwave.value() + (1.0 - sky) * roofed(around.air).value();
    Surroundings {
        sunlight: WattsPerSquareMeter::new(sky * diffuse + lit * beam),
        longwave: WattsPerSquareMeter::new(longwave),
        ..around
    }
}
