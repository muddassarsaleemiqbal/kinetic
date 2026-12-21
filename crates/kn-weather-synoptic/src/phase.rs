//! What falls (`weather-synoptic.md` §3.4). Above the ground, Bourgouin's (2000, *Wea. Forecasting* 15(5)) areas
//! decide: the energy a falling snowflake meets in a warm layer aloft (the positive area, which melts it) and in the
//! cold layer below (the negative area, which refreezes the drops). An area is c_p ∫ (T − T₀) d ln θ, which for a
//! hydrostatic layer is ∫ (T − T₀)(c_p dT + g dz) / T. Near the ground with no warm layer aloft the wet-bulb
//! temperature decides between dry snow, wet snow, drizzle and rain; a deep, strong storm hails.

use kn_math::det;
use kn_units::{JoulesPerKilogram, Kelvin, KilogramsPerSquareMeterSecond, Meters};

use crate::moisture::wet_bulb;

/// 0 °C in kelvin.
const FREEZING: f64 = 273.15;

/// The specific heat of dry air at constant pressure, J/(kg·K), and standard gravity, m/s².
const SPECIFIC_HEAT: f64 = 1_004.0;
const GRAVITY: f64 = 9.806_65;

/// The least warm area aloft that melts snow at all (Bourgouin 2000), J/kg.
const MELTS: f64 = 2.0;

/// The cold area below a warm nose past which the melted drops refreeze into pellets, J/kg.
const REFREEZES: f64 = 60.0;

/// Rates, mm/h: below the first nothing falls; below the second a fine fall is drizzle; past the third, in a storm
/// past the convective energy below, hail.
const TRACE: f64 = 0.05;
const DRIZZLE: f64 = 0.5;
const HAIL_RATE: f64 = 35.0;
const HAIL_ENERGY: f64 = 1_200.0;

/// Wet-bulb bounds, °C: above the first rain (drizzle above the second), below the third dry snow.
const RAIN: f64 = 1.2;
const DRIZZLE_WET_BULB: f64 = 0.5;
const DRY_SNOW: f64 = -0.5;

/// What is falling.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum PrecipKind {
    /// Nothing, or a trace.
    #[default]
    None,
    /// Fine drops from low stratus.
    Drizzle,
    /// Rain.
    Rain,
    /// Rain that freezes on what it falls on: glaze.
    FreezingRain,
    /// Ice pellets, melted aloft and refrozen on the way down.
    Sleet,
    /// Snow near melting.
    WetSnow,
    /// Cold, dry snow.
    DrySnow,
    /// Hail from a strong convective storm.
    Hail,
}

/// One level of a sounding.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Level {
    /// Its height above the ground.
    pub height: Meters,
    /// The air's temperature there.
    pub temperature: Kelvin,
}

/// The area of one linear piece of the sounding from (z₀, T₀) to (z₁, T₁), J/kg, signed by its side of 0 °C.
fn piece(bottom: (f64, f64), top: (f64, f64)) -> f64 {
    let (dz, dt) = (top.0 - bottom.0, top.1 - bottom.1);
    if dz <= 0.0 || bottom.1 <= 0.0 || top.1 <= 0.0 {
        return 0.0;
    }
    let lapse = dt / dz;
    let integral = if dt.abs() < 1e-9 {
        dz * (1.0 - FREEZING / bottom.1)
    } else {
        dz - FREEZING * det::ln(top.1 / bottom.1) / lapse
    };
    (SPECIFIC_HEAT * lapse + GRAVITY) * integral
}

/// The sounding's layers from the ground up, each one side of 0 °C, as their signed areas: positive warm, negative
/// cold. Neighbouring pieces on the same side join.
#[must_use]
pub fn areas(sounding: &[Level]) -> Vec<JoulesPerKilogram> {
    let mut layers: Vec<f64> = Vec::new();
    let points = sounding.iter().map(|level| (level.height.value(), level.temperature.value()));
    for (bottom, top) in points.clone().zip(points.skip(1)) {
        let crossing = (bottom.1 - FREEZING) * (top.1 - FREEZING) < 0.0;
        let middle = (bottom.0 + (FREEZING - bottom.1) / (top.1 - bottom.1) * (top.0 - bottom.0), FREEZING);
        let pieces = if crossing { [(bottom, middle), (middle, top)] } else { [(bottom, top), (top, top)] };
        for (low, high) in pieces {
            let area = piece(low, high);
            if area == 0.0 {
                continue;
            }
            match layers.last_mut() {
                Some(last) if (*last > 0.0) == (area > 0.0) => *last += area,
                _ => layers.push(area),
            }
        }
    }
    layers.into_iter().map(JoulesPerKilogram::new).collect()
}

/// What falls at `rate` (liquid equivalent), with `convective` of it from convection under `energy` of convective
/// available potential energy, through `sounding` (ground first) with relative humidity `humidity` at the ground.
#[must_use]
pub fn classify(
    rate: KilogramsPerSquareMeterSecond,
    convective: KilogramsPerSquareMeterSecond,
    energy: JoulesPerKilogram,
    sounding: &[Level],
    humidity: f64,
) -> PrecipKind {
    let (r, storm) = (rate.value() * 3_600.0, convective.value() * 3_600.0);
    if r < TRACE {
        return PrecipKind::None;
    }
    if storm > HAIL_RATE && energy.value() > HAIL_ENERGY {
        return PrecipKind::Hail;
    }
    let layers = areas(sounding);
    if let [cold, warm, ..] = layers.as_slice()
        && cold.value() < 0.0
        && warm.value() >= MELTS
    {
        return if -cold.value() > REFREEZES { PrecipKind::Sleet } else { PrecipKind::FreezingRain };
    }
    let Some(ground) = sounding.first() else { return PrecipKind::None };
    let bulb = wet_bulb(ground.temperature, humidity).value() - FREEZING;
    if r < DRIZZLE && bulb > DRIZZLE_WET_BULB {
        PrecipKind::Drizzle
    } else if bulb > RAIN {
        PrecipKind::Rain
    } else if bulb >= DRY_SNOW {
        PrecipKind::WetSnow
    } else {
        PrecipKind::DrySnow
    }
}
