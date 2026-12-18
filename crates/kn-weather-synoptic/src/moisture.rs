//! The air's moisture aloft (`weather-synoptic.md` §3.1): where a lifted parcel saturates, by Bolton (1980, eq. 22,
//! the relative-humidity form) and by Espy's rule of thumb, and the wet-bulb temperature that decides snow from rain
//! (Stull 2011, *J. Appl. Meteor. Climatol.* 50, 2267–2269).

use kn_math::det;
use kn_units::{Kelvin, Meters, Pascals};

/// The dry adiabatic lapse rate g₀ / c_p, K/m.
pub const DRY_LAPSE: f64 = 0.009_76;

/// The lifting condensation level.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Condensation {
    /// The parcel's temperature there.
    pub temperature: Kelvin,
    /// Its height above the start.
    pub height: Meters,
}

/// The lifting condensation level of air at `temperature` and relative humidity `humidity` (0 to 1), by Bolton:
/// T_LCL = 1 / (1 / (T − 55) − ln RH / 2840) + 55, reached by dry-adiabatic ascent.
#[must_use]
pub fn condensation(temperature: Kelvin, humidity: f64) -> Condensation {
    let t = temperature.value();
    let rh = humidity.clamp(0.01, 1.0);
    let level = 1.0 / (1.0 / (t - 55.0) - det::ln(rh) / 2_840.0) + 55.0;
    Condensation {
        temperature: Kelvin::new(level).unwrap_or(temperature),
        height: Meters::new(((t - level) / DRY_LAPSE).max(0.0)),
    }
}

/// Espy's rule: about 125 m of lift for each kelvin between the air and its dew point.
#[must_use]
pub fn espy(temperature: Kelvin, dew_point: Kelvin) -> Meters {
    Meters::new(125.0 * (temperature.value() - dew_point.value()).max(0.0))
}

/// The wet-bulb temperature of air at `temperature` and relative humidity `humidity` (0 to 1) at sea-level pressure,
/// by Stull's fit (within about 1 K for humidity 5–99 % and −20 to 50 °C).
#[must_use]
pub fn wet_bulb(temperature: Kelvin, humidity: f64) -> Kelvin {
    let t = temperature.value() - 273.15;
    let rh = 100.0 * humidity.clamp(0.05, 1.0);
    let celsius = t * det::atan(0.151_977 * det::sqrt(rh + 8.313_659)) + det::atan(t + rh) - det::atan(rh - 1.676_331)
        + 0.003_918_38 * det::pow(rh, 1.5) * det::atan(0.023_101 * rh)
        - 4.686_035;
    Kelvin::from_celsius(celsius).unwrap_or(temperature)
}

/// The saturated (moist) adiabatic lapse rate at `temperature` and `pressure`, K/m: Γ_m = g (1 + L_v r_s / (R_d T)) /
/// (c_p + L_v² r_s ε / (R_d T²)) (Wallace & Hobbs 2006, §3.7; AMS Glossary, "saturation-adiabatic lapse rate").
#[must_use]
pub fn moist_lapse(temperature: Kelvin, pressure: Pascals) -> f64 {
    const LATENT: f64 = 2.501e6;
    const DRY_GAS: f64 = 287.04;
    const RATIO: f64 = 0.622;
    const HEAT: f64 = 1_004.0;
    const GRAVITY: f64 = 9.806_65;
    let t = temperature.value();
    let vapour = kn_weather_radiation::moist::saturation(temperature).value();
    let mixing = RATIO * vapour / (pressure.value() - vapour).max(1.0);
    GRAVITY * (1.0 + LATENT * mixing / (DRY_GAS * t)) / (HEAT + LATENT * LATENT * mixing * RATIO / (DRY_GAS * t * t))
}
