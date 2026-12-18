//! When the thunder arrives: the strike's distance over the speed of sound in the air between, a = √(γ R T) with
//! γ = 1.4 and R = 287.052 87 J/(kg·K) (ISO 2533:1975, 340.294 m/s at 15 °C).

use kn_math::det;
use kn_units::{Kelvin, Meters, MetersPerSecond, Seconds};

/// Dry air's ratio of specific heats.
const GAMMA: f64 = 1.4;

/// Dry air's gas constant, J/(kg·K).
const GAS: f64 = 287.052_87;

/// The speed of sound in air at `temperature`.
#[must_use]
pub fn sound_speed(temperature: Kelvin) -> MetersPerSecond {
    MetersPerSecond::new(det::sqrt(GAMMA * GAS * temperature.value()))
}

/// The thunder's delay after a strike `distance` away through air at `temperature`.
#[must_use]
pub fn thunder_delay(distance: Meters, temperature: Kelvin) -> Seconds {
    Seconds::new(distance.value().abs() / sound_speed(temperature).value().max(1.0))
}

#[cfg(test)]
mod tests;
