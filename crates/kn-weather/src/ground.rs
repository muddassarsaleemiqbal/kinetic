//! The weather on the ground over the map (`weather-precip.md` §5; `weather.md` §6, phase C): a road film and a
//! snowpack in every grid cell, stepped with the cell's weather. Rain and drizzle wet the film, freezing rain wets it
//! and freezes there, and snow, sleet and hail build the pack. The film drains and dries by Penman; the pack settles,
//! and the sky, the sun and the air's heat melt it into the film. This is the whole map's ground, 65,000 cells of it,
//! so the road's skin is taken at the air's temperature with 2 cm of asphalt's heat storage, and the sky's light is the
//! one at the map's centre; the roads where something drives stand on columns of their own (`kn_couple_weather::roads`),
//! which start from this film.

use kn_units::WattsPerSquareMeter;
use kn_units::{JoulesPerSquareMeterKelvin, Kelvin, KilogramsPerSquareMeterSecond, MetersPerSecond, Seconds};
use kn_weather_radiation::ground::convection;
use kn_weather_surface::ice::FREEZING;
use kn_weather_surface::runoff::smooths;
use kn_weather_surface::snow::rain_heat;
use kn_weather_surface::{Drying, Film, Road, Snowpack, penman};
use kn_weather_synoptic::{PrecipKind, Sample};

/// The Stefan–Boltzmann constant, W/(m²·K⁴).
const STEFAN: f64 = 5.670_374_419e-8;

/// The heat 2 cm of asphalt stores per kelvin, J/(m²·K): 0.02 m × 2.2 MJ/(m³·K).
const ASPHALT: f64 = 44_000.0;

/// The 2 m wind's share of the 10 m wind over short ground (FAO-56 eq. 47: 4.87 / ln(67.8 × 10 − 5.42)).
pub(crate) const TWO_METRE: f64 = 0.748;

/// The share of sunlight a dark road takes in, and a snowpack.
const ROAD_TAKES: f64 = 0.9;
const SNOW_TAKES: f64 = 0.2;

/// The emissivity of a road and of snow.
const ROAD_EMITS: f64 = 0.93;
const SNOW_EMITS: f64 = 0.98;

/// The light the ground sees from above.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sky {
    /// Sunlight on a level surface.
    pub sunlight: WattsPerSquareMeter,
    /// Longwave down from the sky.
    pub longwave: WattsPerSquareMeter,
}

impl Default for Sky {
    fn default() -> Self {
        Self { sunlight: WattsPerSquareMeter::new(0.0), longwave: WattsPerSquareMeter::new(0.0) }
    }
}

/// The weather's mark on one cell of ground.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Cover {
    /// The water, ice and salt on its roads.
    pub film: Film,
    /// Its snow.
    pub snow: Snowpack,
    /// How fast that snow melts and runs off over the ground.
    pub melting: KilogramsPerSquareMeterSecond,
    /// The rain that has beaten its bare soil since the weather began, its thaws counted as rain, kg/m²
    /// (`kn_weather_surface::runoff::smooths`): what smooths shallow ruts.
    pub beaten: f64,
    /// Whether its surface was frozen when it was last stepped.
    pub frozen: bool,
}

/// What the sky gives a surface at `temperature` taking in `takes` of the sunlight and emitting `emits`.
fn radiation(sky: &Sky, temperature: f64, takes: f64, emits: f64) -> f64 {
    let squared = temperature * temperature;
    takes * sky.sunlight.value() + emits * (sky.longwave.value() - STEFAN * squared * squared)
}

/// The share of sunlight bare soil takes in, and its emissivity (T. R. Oke, *Boundary Layer Climates*, 2nd ed., 1987, table 1.1: soils 5 to
/// 40 % reflected, 0.90 to 0.98 emitted).
const SOIL_TAKES: f64 = 0.8;
const SOIL_EMITS: f64 = 0.95;

/// The temperature bare ground's skin is at in `weather` under `sky`: where what the air's wind and its own glow carry off is what the sky
/// gives it, its glow taken in a straight line from the air's temperature. A clear night has it under the air's, and frost in the ground
/// before the air freezes.
#[must_use]
pub fn bare_skin(weather: &Sample, sky: &Sky) -> Kelvin {
    let air = weather.temperature.value();
    let wind = MetersPerSecond::new(weather.wind.speed().value() * TWO_METRE);
    let gives = convection(wind).value() + 4.0 * SOIL_EMITS * STEFAN * air * air * air;
    Kelvin::new(air + radiation(sky, air, SOIL_TAKES, SOIL_EMITS) / gives).unwrap_or(weather.temperature)
}

/// How fast standing water dries in `weather` under `sky`: Penman's rate for a dark wet surface at the air's
/// temperature, with the 2 m wind. The road film dries at it, and the terrain's puddles are given it.
#[must_use]
pub fn drying(weather: &Sample, sky: &Sky) -> KilogramsPerSquareMeterSecond {
    let air = weather.temperature;
    penman(&Drying {
        temperature: air,
        humidity: weather.humidity,
        wind: MetersPerSecond::new(weather.wind.speed().value() * TWO_METRE),
        net: WattsPerSquareMeter::new(radiation(sky, air.value(), ROAD_TAKES, ROAD_EMITS)),
        pressure: weather.pressure,
    })
}

impl Cover {
    /// `dt` of `weather` and `sky` over the cell.
    pub fn step(&mut self, weather: &Sample, sky: &Sky, road: &Road, dt: Seconds) {
        let rate = weather.rate.value().max(0.0);
        let (rain, snow) = match weather.kind {
            PrecipKind::DrySnow | PrecipKind::WetSnow | PrecipKind::Sleet | PrecipKind::Hail => (0.0, rate),
            PrecipKind::None => (0.0, 0.0),
            _ => (rate, 0.0),
        };
        let air = weather.temperature;
        self.snow.fall(KilogramsPerSquareMeterSecond::new(snow), air, dt);
        let wind = MetersPerSecond::new(weather.wind.speed().value() * TWO_METRE);
        if self.snow.water.value() > 0.0 {
            let pack = self.snow.temperature.value();
            let held = convection(wind).value() * (air.value() - pack);
            let rained = rain_heat(KilogramsPerSquareMeterSecond::new(rain), air).value();
            let net = radiation(sky, pack, SNOW_TAKES, SNOW_EMITS) + held + rained;
            self.snow.settle(dt);
            let melted = self.snow.melt(WattsPerSquareMeter::new(net), dt);
            self.film.water += melted;
            self.melting = KilogramsPerSquareMeterSecond::new(melted.value() / dt.value().max(f64::MIN_POSITIVE));
        } else {
            self.melting = KilogramsPerSquareMeterSecond::new(0.0);
        }
        let falling = KilogramsPerSquareMeterSecond::new(rain);
        let frozen = air.value() < FREEZING;
        if self.snow.water.value() <= 0.0 {
            self.beaten += smooths(falling, (self.frozen, frozen), dt);
        }
        self.frozen = frozen;
        self.film.step(road, dt, falling, drying(weather, sky));
        self.film.settle(air, JoulesPerSquareMeterKelvin::new(ASPHALT));
    }
}

#[cfg(test)]
mod tests;
