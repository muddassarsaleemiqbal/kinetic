//! The weather at one place on the map: the grid cell it lies in, that cell's ground and cover, and the sun, sky, air and
//! rain a surface there stands under, as the ground's columns take them (`weather-radiation.md` §3.2).

use kn_units::{DeltaKelvin, Kelvin, KilogramsPerSquareMeterSecond, Meters, MetersPerSecond, PerMeter, Seconds};
use kn_weather_radiation::Surroundings;
use kn_weather_radiation::moist::vapour;
use kn_weather_surface::drift::{LOOSE, suspended, veil};
use kn_weather_surface::ice::FREEZING;
use kn_weather_synoptic::climate::LAPSE;
use kn_weather_synoptic::visibility::{THRESHOLD, range};
use kn_weather_synoptic::{Climate, PrecipKind};

use super::phases::{real, whole};
use super::state::WeatherWorld;
use crate::ground::{Cover, TWO_METRE};

impl WeatherWorld {
    /// The grid cell holding (`east`, `north`), as its column from the west and its row from the south, clamped to the
    /// grid's edge.
    #[must_use]
    pub fn cell(&self, east: Meters, north: Meters) -> Option<(usize, usize)> {
        let last = real(self.grid.size().checked_sub(1)?);
        let place =
            |value: Meters| usize::try_from(whole((value.value() / self.grid.spacing().value()).clamp(0.0, last)));
        Some((place(east).ok()?, place(north).ok()?))
    }

    /// Where the middle of the grid's cell at `column` and `row` lies, east and north.
    #[must_use]
    pub fn middle(&self, (column, row): (usize, usize)) -> (Meters, Meters) {
        let at = |index: usize| Meters::new((real(index) + 0.5) * self.grid.spacing().value());
        (at(column), at(row))
    }

    /// The ground's cover in the cell holding (`east`, `north`), clamped to the grid's edge.
    #[must_use]
    pub fn cover(&self, east: Meters, north: Meters) -> Option<Cover> {
        self.covers.get(self.index(east, north)?).copied()
    }

    /// The ground's height in the cell holding (`east`, `north`), clamped to the grid's edge.
    #[must_use]
    pub fn height(&self, east: Meters, north: Meters) -> Option<Meters> {
        self.grid.grounds().get(self.index(east, north)?).map(|ground| ground.height)
    }

    /// What a surface near the ground at (`east`, `north`) stands under at `time`: the sun, the sky, the air, the wind
    /// at 2 m and the rain.
    #[must_use]
    pub fn around(&self, time: Seconds, east: Meters, north: Meters) -> Option<Surroundings> {
        let weather = self.weather(east, north)?;
        let light = self.light(time, east, north, self.height(east, north)?)?;
        let liquid = matches!(weather.kind, PrecipKind::Drizzle | PrecipKind::Rain | PrecipKind::FreezingRain);
        Some(Surroundings {
            sunlight: light.sunlight.global,
            longwave: light.longwave,
            air: weather.temperature,
            vapour: vapour(weather.temperature, weather.humidity),
            pressure: weather.pressure,
            wind: MetersPerSecond::new(weather.wind.speed().value() * TWO_METRE),
            rain: if liquid { weather.rate } else { KilogramsPerSquareMeterSecond::new(0.0) },
        })
    }

    /// How far one can see at (`east`, `north`) from `height` over the ground: through the grid's haze, fog and what falls, and the loose dry snow the
    /// wind has lifted there (`weather-synoptic.md` §4).
    #[must_use]
    pub fn sight(&self, east: Meters, north: Meters, height: Meters) -> Option<Meters> {
        let (sample, snow) = (self.weather(east, north)?, self.cover(east, north)?.snow);
        let loose =
            snow.water.value() > 0.0 && snow.density.value() < LOOSE.value() && snow.temperature.value() < FREEZING;
        if !loose {
            return Some(sample.visibility);
        }
        let hangs = suspended(sample.wind.speed(), sample.temperature, height);
        let hidden = THRESHOLD / sample.visibility.value().max(1e-3) + veil(hangs, height).value();
        Some(range(PerMeter::new(hidden)))
    }

    /// The sea's surface temperature at `time` (`Climate::sea`).
    #[must_use]
    pub fn sea(&self, time: Seconds) -> Kelvin {
        Climate::default().sea(&self.driver.settings().calendar, time)
    }

    /// The ground's temperature `depth` down at (`east`, `north`) at `time`: the season's wave in the climate's mean air,
    /// less the air's lapse to the ground's height.
    #[must_use]
    pub fn subsoil(&self, time: Seconds, east: Meters, north: Meters, depth: Meters) -> Option<Kelvin> {
        let ground = self.grid.grounds().get(self.index(east, north)?)?;
        let climate = Climate::default();
        let inland = climate.continentality(ground.coast);
        let sea = climate.ground(&self.driver.settings().calendar, time, depth, inland);
        Some(sea + DeltaKelvin::new(-LAPSE * ground.height.value()))
    }

    /// Where the cell holding (`east`, `north`) stands in the grid's row-by-row order.
    fn index(&self, east: Meters, north: Meters) -> Option<usize> {
        let (column, row) = self.cell(east, north)?;
        Some(row.saturating_mul(self.grid.size()).saturating_add(column))
    }
}
