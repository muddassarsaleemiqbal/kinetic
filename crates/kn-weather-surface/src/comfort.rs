//! How cold the wind feels: the wind chill equivalent temperature of Osczevski & Bluestein (2005), adopted by the
//! weather services of Canada and the United States, T_wc = 13.12 + 0.6215 T − 11.37 V^0.16 + 0.3965 T V^0.16 with T in
//! °C and V the 10 m wind in km/h, defined at or below 10 °C and above 4.8 km/h; elsewhere it is the air temperature. What it does to bare skin is
//! Environment and Climate Change Canada's scale of it (*Wind chill index*, canada.ca).

use kn_math::det;
use kn_units::{Kelvin, MetersPerSecond, Seconds};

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

/// How soon at the latest bare skin freezes where it feels as cold as `felt` ([`wind_chill`]): in half an hour from −28 °C, in ten minutes
/// from −40, five from −48 and two from −55; `None` where it does not in half an hour.
#[must_use]
pub fn frostbite(felt: Kelvin) -> Option<Seconds> {
    let minutes = match felt.value() - 273.15 {
        c if c <= -55.0 => 2.0,
        c if c <= -48.0 => 5.0,
        c if c <= -40.0 => 10.0,
        c if c <= -28.0 => 30.0,
        _ => return None,
    };
    Some(Seconds::new(60.0 * minutes))
}

#[cfg(test)]
mod tests;
