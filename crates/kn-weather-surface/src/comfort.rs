//! How cold the wind feels: the wind chill equivalent temperature of Osczevski & Bluestein (2005), adopted by the
//! weather services of Canada and the United States, T_wc = 13.12 + 0.6215 T − 11.37 V^0.16 + 0.3965 T V^0.16 with T in
//! °C and V the 10 m wind in km/h, defined at or below 10 °C and above 4.8 km/h; elsewhere it is the air temperature.

use kn_math::det;
use kn_units::{Kelvin, MetersPerSecond};

use crate::ice::kelvin;

/// The wind chill in air at `temperature` with a 10 m wind of `wind`.
#[must_use]
pub fn wind_chill(temperature: Kelvin, wind: MetersPerSecond) -> Kelvin {
    let celsius = temperature.value() - 273.15;
    let speed = wind.value().abs() * 3.6;
    if celsius > 10.0 || speed <= 4.8 {
        return temperature;
    }
    let power = det::pow(speed, 0.16);
    kelvin(273.15 + 13.12 + 0.6215 * celsius - 11.37 * power + 0.3965 * celsius * power)
}

#[cfg(test)]
mod tests;
