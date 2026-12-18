//! Evaporation from a wet surface by Penman's combination equation (Penman 1948; Shuttleworth 1993, eq. 4.2.30, in
//! the FAO-56 working units of Allen et al. 1998): the energy term weighted by the slope Δ of the saturation curve and
//! the aerodynamic term by the psychrometric constant γ, with Penman's wind function 6.43 (1 + 0.536 u₂).

use kn_math::det;
use kn_units::{Kelvin, KilogramsPerSquareMeterSecond, MetersPerSecond, Pascals, WattsPerSquareMeter};

/// The latent heat of vaporisation at 20 °C, MJ/kg (FAO-56 uses 2.45; the design's 2.453 is 20 °C's).
const VAPORISATION: f64 = 2.453;

/// The specific heat of air at constant pressure, MJ/(kg·K).
const SPECIFIC_HEAT: f64 = 1.013e-3;

/// Water vapour's molar mass over dry air's.
const EPSILON: f64 = 0.622;

/// Seconds in a day.
const DAY: f64 = 86_400.0;

/// The saturation vapour pressure over water at `celsius`, kPa (Tetens 1930 in Murray's 1967 constants; FAO-56 eq. 11).
#[must_use]
pub fn saturation_kpa(celsius: f64) -> f64 {
    0.6108 * det::exp(17.27 * celsius / (celsius + 237.3))
}

/// The slope of the saturation curve at `celsius`, kPa/K (FAO-56 eq. 13).
#[must_use]
pub fn slope_kpa(celsius: f64) -> f64 {
    let sum = celsius + 237.3;
    4098.0 * saturation_kpa(celsius) / (sum * sum)
}

/// The psychrometric constant at `pressure`, kPa/K: c_p p / (ε λ) (FAO-56 eq. 8).
#[must_use]
pub fn psychrometric(pressure: Pascals) -> f64 {
    SPECIFIC_HEAT * pressure.value() / 1000.0 / (EPSILON * VAPORISATION)
}

/// The air a wet surface dries in.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Drying {
    /// The air's temperature.
    pub temperature: Kelvin,
    /// Its relative humidity, 0 to 1.
    pub humidity: f64,
    /// The wind 2 m up.
    pub wind: MetersPerSecond,
    /// The surface's net radiation, sun and sky less what it gives off.
    pub net: WattsPerSquareMeter,
    /// The air's pressure.
    pub pressure: Pascals,
}

/// Penman's potential evaporation from a wet surface in `air`, never negative (dew is the radiation crate's).
#[must_use]
pub fn penman(air: &Drying) -> KilogramsPerSquareMeterSecond {
    let celsius = air.temperature.value() - 273.15;
    let saturated = saturation_kpa(celsius);
    let deficit = saturated * (1.0 - air.humidity.clamp(0.0, 1.0));
    let slope = slope_kpa(celsius);
    let gamma = psychrometric(air.pressure);
    let energy = air.net.value() * DAY / 1.0e6 / VAPORISATION;
    let aero = 6.43 * (1.0 + 0.536 * air.wind.value().max(0.0)) * deficit / VAPORISATION;
    let per_day = (slope * energy + gamma * aero) / (slope + gamma);
    KilogramsPerSquareMeterSecond::new(per_day.max(0.0) / DAY)
}

#[cfg(test)]
mod tests;
