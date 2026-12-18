//! The weather as the air `kn-atmo` samples (`weather.md` §2, item 1). A weather sample gives the pressure at sea
//! level and the temperature near the ground; `kn-atmo` takes offsets at sea level and runs its own lapse up from
//! there (ISO 2533 with the offset tapering to the tropopause, `air-water-atmosphere.md` §1.2). So the sea-level
//! temperature is solved from the ground's, and the air reads back the weather's own temperature at the ground's
//! height. Rain and drizzle carry liquid water: Best's rain water content, `W = 67 R^0.846` mg/m³, with the median
//! volume diameter of the Marshall–Palmer drop spectrum, `D₀ = 3.67 / Λ`, `Λ = 4.1 R^−0.21` mm⁻¹, for `R` in mm/h
//! (Best 1950, *Q. J. R. Meteorol. Soc.* 76; Marshall & Palmer 1948, *J. Meteorol.* 5). `kn-atmo` lets it ice only
//! between −40 and 0 °C, so it is handed on whatever the temperature.

use kn_atmo::{Air, Cloud, SurfaceWeather, geopotential};
use kn_math::DVec3;
use kn_math::det;
use kn_units::{DeltaKelvin, KilogramsPerCubicMeter, Meters, Pascals};
use kn_weather_synoptic::{PrecipKind, Sample};

/// The standard atmosphere's sea-level temperature and pressure (ISO 2533).
const T0: f64 = 288.15;
const P0: f64 = 101_325.0;

/// The troposphere's standard lapse rate, K/m, and the tropopause's geopotential height, m (ISO 2533).
const LAPSE: f64 = 0.0065;
const TROPOPAUSE: f64 = 11_000.0;

/// The highest ground the sea-level temperature is solved for, m: well below the tropopause.
const HIGHEST: f64 = 9_000.0;

/// The weather's part of `kn-atmo`'s air: everything but the local roughness, shelters, gusts and wakes.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AirWeather {
    /// The offsets at sea level.
    pub weather: SurfaceWeather,
    /// The relative humidity, 0 to 1.
    pub humidity: f64,
    /// The 10 m wind over open ground, +x east, −z north.
    pub wind10: DVec3,
    /// The liquid water the air carries, and its drops' size.
    pub cloud: Cloud,
}

impl AirWeather {
    /// Lays this weather into `air`, keeping its roughness, shelters, gusts and wakes.
    pub fn apply(&self, air: &mut Air<'_>) {
        air.weather = self.weather;
        air.humidity = self.humidity;
        air.wind10 = self.wind10;
        air.cloud = self.cloud;
    }
}

/// The air of `sample`, a weather sample over ground at `ground` above sea level.
#[must_use]
pub fn air_weather(sample: &Sample, ground: Meters) -> AirWeather {
    let h = geopotential(Meters::new(det::clamp(ground.value(), 0.0, HIGHEST))).value();
    // kn-atmo's lapse is −0.0065 + (T0 − T_sl) / 11 000 K/m, so T(h) = T_sl + lapse · h solves for T_sl.
    let sea = (sample.temperature.value() + LAPSE * h - T0 * h / TROPOPAUSE) / (1.0 - h / TROPOPAUSE);
    AirWeather {
        weather: SurfaceWeather {
            pressure_offset: Pascals::new(sample.pressure.value() - P0),
            temperature_offset: DeltaKelvin::new(sea - T0),
        },
        humidity: det::clamp(sample.humidity, 0.0, 1.0),
        wind10: DVec3::new(sample.wind.east.value(), 0.0, -sample.wind.north.value()),
        cloud: rain_water(sample),
    }
}

/// The liquid water of rain or drizzle falling at the sample's rate, by Best and Marshall–Palmer.
fn rain_water(sample: &Sample) -> Cloud {
    let liquid = matches!(sample.kind, PrecipKind::Drizzle | PrecipKind::Rain | PrecipKind::FreezingRain);
    let rate = sample.rate.value() * 3600.0;
    if !liquid || rate <= 0.0 {
        return Cloud::default();
    }
    Cloud {
        water: KilogramsPerCubicMeter::new(67e-6 * det::pow(rate, 0.846)),
        droplet: Meters::new(3.67 / (4.1 * det::pow(rate, -0.21)) * 1e-3),
    }
}

#[cfg(test)]
mod tests;
