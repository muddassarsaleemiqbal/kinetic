//! Moist air (`weather-synoptic.md` §3.1): saturation over water and ice by Alduchov & Eskridge (1996), *J. Appl.
//! Meteor.* 35(4), 601–609, the dew point and the specific humidity.

use kn_math::det;
use kn_units::{Kelvin, Pascals};

/// 0 °C in kelvin.
const FREEZING: f64 = 273.15;

/// The saturation vapour pressure over flat water (AERK).
#[must_use]
pub fn saturation(temperature: Kelvin) -> Pascals {
    let t = temperature.value() - FREEZING;
    Pascals::new(610.94 * det::exp(17.625 * t / (t + 243.04)))
}

/// The saturation vapour pressure over flat ice (AERKi).
#[must_use]
pub fn saturation_ice(temperature: Kelvin) -> Pascals {
    let t = temperature.value() - FREEZING;
    Pascals::new(611.21 * det::exp(22.587 * t / (t + 273.86)))
}

/// The vapour pressure of air at `temperature` and relative humidity `humidity` (0 to 1) over water.
#[must_use]
pub fn vapour(temperature: Kelvin, humidity: f64) -> Pascals {
    Pascals::new(saturation(temperature).value() * humidity.clamp(0.0, 1.0))
}

/// The dew point of air holding vapour pressure `vapour`: the inverse of [`saturation`].
#[must_use]
pub fn dew_point(vapour: Pascals) -> Kelvin {
    let x = det::ln(vapour.value().max(1e-3) / 610.94);
    let celsius = 243.04 * x / (17.625 - x);
    Kelvin::from_celsius(celsius).unwrap_or(Kelvin::ABSOLUTE_ZERO)
}

/// The specific humidity, kg of vapour per kg of moist air, at vapour pressure `vapour` and air pressure `pressure`.
#[must_use]
pub fn specific(vapour: Pascals, pressure: Pascals) -> f64 {
    let e = vapour.value();
    0.622 * e / (pressure.value() - 0.378 * e).max(1.0)
}

/// How fast [`saturation`] rises with temperature, Pa/K: the AERK form's derivative, e_s · a b / (t + b)².
#[must_use]
pub fn saturation_slope(temperature: Kelvin) -> f64 {
    let t = temperature.value() - FREEZING;
    let shape = t + 243.04;
    saturation(temperature).value() * 17.625 * 243.04 / (shape * shape)
}

/// How fast [`saturation_ice`] rises with temperature, Pa/K.
#[must_use]
pub fn saturation_ice_slope(temperature: Kelvin) -> f64 {
    let t = temperature.value() - FREEZING;
    let shape = t + 273.86;
    saturation_ice(temperature).value() * 22.587 * 273.86 / (shape * shape)
}

/// How fast [`specific`] rises with vapour pressure, per pascal: 0.622 p / (p − 0.378 e)².
#[must_use]
pub fn specific_slope(vapour: Pascals, pressure: Pascals) -> f64 {
    let room = (pressure.value() - 0.378 * vapour.value()).max(1.0);
    0.622 * pressure.value() / (room * room)
}
