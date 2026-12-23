//! The roads where something drives (`weather-radiation.md` §3.2 and §3.4; `weather-precip.md` §2.4): in every weather
//! cell with loaded terrain, a road and a bridge deck, each a column of asphalt, base and soil or open air under the
//! cell's sun, sky, wind and rain (`kn_weather_radiation::ground`), with one film of water, salt, ice and frost on top. So
//! a road is as hot as its asphalt in summer sun, cools under a clear night sky below the air, takes on dew, and
//! hoarfrost below 0 °C, and freezes its water at the brine's own point, a bridge deck, with no warm soil under it, first.
//!
//! The columns run only there: the map's 65,000 cells would cost tens of milliseconds a second. A cell first entered, or
//! entered after a skip, is taken to have stood under its weather as it is for two days, the sun going round, which
//! brings the asphalt and its base to the day's cycle; the film is then the one the map's own ground kept
//! ([`kn_weather::ground`]), and never less than the dew or frost the two days left. A cell nothing stands in is forgotten.
//!
//! A road under a roof ([`kn_terrain_world::Roof`]) is a third column in the same air, under a roof as warm as that air: dry, cool
//! by day, and free of frost on a clear night.
//!
//! The road is a bared one: snow lying on it is the terrain's, cell by cell, as a plough may have cleared it; the snow's
//! melt runs over the road, where it freezes again at night.

use std::collections::BTreeMap;

use kn_terrain_world::RoadFilm;
use kn_units::{Kelvin, KilogramsPerSquareMeter, KilogramsPerSquareMeterSecond, Meters, Seconds, WattsPerSquareMeter};
use kn_weather::WeatherWorld;
use kn_weather_radiation::ground::{Column, Surroundings};
use kn_weather_surface::{Film, Road};

use crate::terrain::{road_film, roofed};

/// The longest step a column is given, s: the weather's own stretch of a skip. Weather that jumps further has skipped,
/// and the roads start again from the ground it kept.
pub(crate) const STRETCH: f64 = 600.0;

/// How deep a road's column goes: 5 cm of asphalt, 25 cm of base and 1.2 m of subgrade ([`Column::road`]).
pub(crate) const SUBGRADE: Meters = Meters::new(1.5);

/// How long a road first entered has stood under the weather as it is, s.
const SOAKED: f64 = 2.0 * 86_400.0;

/// The salt under which a surface is unsalted again, kg/m²: a hundredth of a gritter's 10 g/m².
const WASHED: f64 = 1e-4;

/// A road's or a bridge deck's surface: its column of heat, and the water, ice, salt and frost on it.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Surface {
    /// The layers' heat, and the film as its step last left it.
    column: Column,
    /// The water, ice and salt on top.
    film: Film,
}

impl Surface {
    /// The surface of `column` with `film` on it.
    #[must_use]
    pub fn new(column: Column, film: Film) -> Self {
        Self { column, film }
    }

    /// Its temperature.
    #[must_use]
    pub fn temperature(&self) -> Kelvin {
        self.column.surface()
    }

    /// The water, ice and salt on it.
    #[must_use]
    pub fn film(&self) -> &Film {
        &self.film
    }

    /// Strews `salt` on it.
    pub fn strew(&mut self, salt: KilogramsPerSquareMeter) {
        self.film.salt += KilogramsPerSquareMeter::new(salt.value().max(0.0));
    }

    /// The hoarfrost on it.
    #[must_use]
    pub fn frost(&self) -> KilogramsPerSquareMeter {
        self.column.wet.frost
    }

    /// `dt` under `around`, draining as `road`, with `melting` of snow running onto it: the film fills and drains, the
    /// heat balance dries it or lays dew or frost, and it freezes or melts at its brine's freezing point. Frost on a wet
    /// or a thawing surface is ice in the film.
    pub fn step(&mut self, road: &Road, dt: Seconds, around: &Surroundings, melting: KilogramsPerSquareMeterSecond) {
        let Self { column, film } = self;
        film.step(road, dt, around.rain + melting, KilogramsPerSquareMeterSecond::new(0.0));
        (column.wet.water, column.wet.ice) = (film.water, film.ice);
        column.step_settling(dt, around, |wet, skin, storage| {
            (film.water, film.ice) = (wet.water, wet.ice);
            if film.water.value() > 0.0 || skin.value() > film.freezing_point().value() {
                film.ice += core::mem::take(&mut wet.frost);
            }
            let settled = film.settle(skin, storage);
            (wet.water, wet.ice) = (film.water, film.ice);
            settled
        });
    }

    /// `dt` to `now` of `weather` on a salted surface at (`east`, `north`), draining as `road`: whether salt still lies on it.
    /// One that slept through more than a stretch goes back to its road.
    pub(crate) fn step_salted(
        &mut self,
        road: &Road,
        (weather, now): (&WeatherWorld, Seconds),
        dt: Seconds,
        (east, north): (Meters, Meters),
    ) -> bool {
        let Some(around) = weather.around(now, east, north) else { return false };
        if !(0.0..=STRETCH).contains(&dt.value()) {
            return false;
        }
        self.step(road, dt, &around, weather.cover(east, north).unwrap_or_default().melting);
        self.film.salt.value() > WASHED
    }

    /// Two days pass over it under the weather at (`east`, `north`) as it is, dry, up to `now`; then `film` lies on it
    /// where that holds more than the dew the two days left.
    pub(crate) fn soak(
        &mut self,
        weather: &WeatherWorld,
        now: Seconds,
        (east, north): (Meters, Meters),
        film: &Film,
        road: &Road,
        stands: impl Fn(Seconds, Surroundings) -> Surroundings,
    ) {
        let none = KilogramsPerSquareMeterSecond::new(0.0);
        let mut before = SOAKED;
        while before > 0.0 {
            before -= STRETCH;
            let then = Seconds::new(now.value() - before);
            if let Some(around) = weather.around(then, east, north) {
                let around = stands(then, Surroundings { rain: none, ..around });
                self.step(road, Seconds::new(STRETCH), &around, none);
            }
        }
        if film.water.value() + film.ice.value() > self.film.water.value() + self.film.ice.value() {
            self.film = *film;
        }
    }
}

/// What a surface under a roof stands in, `around` being the open's: its air and wind, and a roof as warm as that air for
/// sun, sky and rain.
fn under(around: Surroundings) -> Surroundings {
    let none = KilogramsPerSquareMeterSecond::new(0.0);
    Surroundings { sunlight: WattsPerSquareMeter::new(0.0), longwave: roofed(around.air), rain: none, ..around }
}

/// The roads of one weather cell.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Stretch {
    /// The road on the ground.
    pub road: Surface,
    /// A bridge deck.
    pub bridge: Surface,
    /// The road under a roof, that neither sun nor rain nor the night sky gets at.
    pub roofed: Surface,
}

impl Stretch {
    /// The road and the bridge at (`east`, `north`), draining as `road`, stood under the weather there for two days up
    /// to `now`.
    #[must_use]
    pub fn new(weather: &WeatherWorld, now: Seconds, (east, north): (Meters, Meters), road: &Road) -> Self {
        let air = weather.weather(east, north).map_or(Kelvin::STANDARD_AMBIENT, |sample| sample.temperature);
        let deep = weather.subsoil(now, east, north, SUBGRADE).unwrap_or(air);
        let film = weather.cover(east, north).unwrap_or_default().film;
        let mut stretch = Self {
            road: Surface::new(Column::road(deep), Film::default()),
            bridge: Surface::new(Column::bridge(air), Film::default()),
            roofed: Surface::new(Column::road(deep), Film::default()),
        };
        for surface in [&mut stretch.road, &mut stretch.bridge] {
            surface.soak(weather, now, (east, north), &film, road, |_, around| around);
        }
        stretch.roofed.soak(weather, now, (east, north), &Film::default(), road, |_, around| under(around));
        stretch
    }

    /// `dt` to `now` under the weather at (`east`, `north`), draining as `road`.
    pub fn step(
        &mut self,
        weather: &WeatherWorld,
        now: Seconds,
        dt: Seconds,
        (east, north): (Meters, Meters),
        road: &Road,
    ) {
        let Some(around) = weather.around(now, east, north) else { return };
        let melting = weather.cover(east, north).unwrap_or_default().melting;
        for surface in [&mut self.road, &mut self.bridge] {
            surface.step(road, dt, &around, melting);
        }
        self.roofed.step(road, dt, &under(around), KilogramsPerSquareMeterSecond::new(0.0));
    }
}

/// The roads in the weather cells that something stands in.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Roads {
    /// What every road drains as.
    road: Road,
    /// The cells' roads, by column and row, and whether each was asked for since the last step.
    cells: BTreeMap<(usize, usize), (Stretch, bool)>,
    /// The time they have been stepped to.
    at: Seconds,
}

impl Roads {
    /// Roads that drain as `road`.
    #[must_use]
    pub fn new(road: Road) -> Self {
        Self { road, ..Self::default() }
    }

    /// Steps the roads to `now` under `weather`, and forgets the cells nobody asked for since the last step.
    pub fn step(&mut self, weather: &WeatherWorld, now: Seconds) {
        let dt = now - self.at;
        self.at = now;
        if !(0.0..=STRETCH).contains(&dt.value()) {
            self.cells.clear();
        }
        self.cells.retain(|_, (_, asked)| core::mem::take(asked));
        for (&cell, (stretch, _)) in &mut self.cells {
            stretch.step(weather, now, dt, weather.middle(cell), &self.road);
        }
    }

    /// The roads at (`east`, `north`), made if nobody has asked for them since the weather last skipped.
    pub fn at(&mut self, weather: &WeatherWorld, east: Meters, north: Meters) -> Option<&Stretch> {
        let cell = weather.cell(east, north)?;
        let (road, now) = (self.road, self.at);
        let (stretch, asked) = self.cells.entry(cell).or_insert_with(|| {
            let stretch = Stretch::new(weather, now, weather.middle(cell), &road);
            (stretch, true)
        });
        *asked = true;
        Some(stretch)
    }

    /// The film on the ground's road at (`east`, `north`), as the terrain keeps it: `under_roof` for one a roof stands over.
    pub fn film(
        &mut self,
        weather: &WeatherWorld,
        (east, north): (Meters, Meters),
        under_roof: bool,
    ) -> Option<RoadFilm> {
        let road = self.road;
        self.at(weather, east, north).map(|s| road_film(if under_roof { &s.roofed } else { &s.road }, &road))
    }

    /// How its roads drain.
    #[must_use]
    pub const fn road(&self) -> &Road {
        &self.road
    }
}

#[cfg(test)]
mod tests;
