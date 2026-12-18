//! Sunlight above the air and the air mass it crosses (`weather-radiation.md` §2.1).

use kn_math::det;
use kn_units::{Pascals, Radians, WattsPerSquareMeter};

/// The solar constant (Kopp & Lean 2011).
pub const SOLAR_CONSTANT: WattsPerSquareMeter = WattsPerSquareMeter::new(1_361.0);

/// Standard sea-level pressure.
const SEA_LEVEL: f64 = 101_325.0;

/// The sunlight on a surface facing the sun above the air on day `day` of the year: the solar constant corrected for
/// the earth's distance (Spencer 1971; Duffie & Beckman 2013 eq. 1.4.1b).
#[must_use]
pub fn extraterrestrial(day: f64) -> WattsPerSquareMeter {
    let angle = core::f64::consts::TAU * (day - 1.0) / 365.0;
    let (sin1, cos1) = det::sin_cos(angle);
    let (sin2, cos2) = det::sin_cos(2.0 * angle);
    let factor = 1.000_11 + 0.034_221 * cos1 + 0.001_280 * sin1 + 0.000_719 * cos2 + 0.000_077 * sin2;
    WattsPerSquareMeter::new(SOLAR_CONSTANT.value() * factor)
}

/// The relative optical air mass at a zenith angle, corrected for the station's pressure (Kasten & Young 1989); none
/// when the sun is below the horizon.
#[must_use]
pub fn air_mass(zenith: Radians, pressure: Pascals) -> Option<f64> {
    let degrees = zenith.value().to_degrees();
    if degrees >= 90.0 {
        return None;
    }
    let relative = 1.0 / (det::cos(zenith.value()) + 0.505_72 * det::pow(96.079_95 - degrees, -1.636_4));
    Some(relative * pressure.value() / SEA_LEVEL)
}
