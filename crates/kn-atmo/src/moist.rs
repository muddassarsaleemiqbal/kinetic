//! Moist air (`air-water-atmosphere.md` §2.1): the saturation vapour pressure over water and over ice, the density of
//! air holding vapour, its humidity ratios and its dew point.
//!
//! The saturation pressure is the Magnus form with Alduchov and Eskridge's coefficients ("Improved Magnus form
//! approximation of saturation vapor pressure", Journal of Applied Meteorology 35 (4), 1996: AERK over water, AERKi
//! over ice; under 0.35 % from −40 °C to +50 °C). Moist air is an ideal mixture of dry air and vapour (ASHRAE
//! *Handbook: Fundamentals*, 2021, ch. 1): `ρ = p_d / (R_d T) + e / (R_v T)`, lighter than dry air at the same
//! pressure and temperature, as vapour's molar mass is the smaller.

use kn_units::{DeltaKelvin, Kelvin, KilogramsPerCubicMeter, Pascals};

use crate::isa::R_DRY;

/// The specific gas constant of water vapour, J/(kg·K) (ASHRAE Fundamentals 2021, ch. 1).
pub const R_VAPOUR: f64 = 461.52;
/// The ratio of the gas constants, `ε = R_d / R_v`, the molar masses' ratio.
pub const EPSILON: f64 = R_DRY / R_VAPOUR;
/// The largest share of the pressure the vapour may take (§2.1), so the dry air's never reaches zero.
const MOST_VAPOUR: f64 = 0.99;
/// Alduchov and Eskridge's AERK coefficients over water: `e_s = A exp(B t / (t + C))`, `t` in °C.
const WATER: (f64, f64, f64) = (610.94, 17.625, 243.04);
/// Their AERKi coefficients over ice.
const ICE: (f64, f64, f64) = (611.21, 22.587, 273.86);
/// The freezing point, K.
const FREEZING: f64 = 273.15;

/// Moist air at a temperature, pressure and relative humidity.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MoistAir {
    /// The mixture's density.
    pub density: KilogramsPerCubicMeter,
    /// The vapour's partial pressure, `e`.
    pub vapour_pressure: Pascals,
    /// The saturation vapour pressure at the temperature, `e_s`.
    pub saturation_pressure: Pascals,
    /// The dew point, where `e` would saturate (over water above freezing, over ice below).
    pub dew_point: Kelvin,
    /// Specific humidity, `q = ε e / (p − (1 − ε) e)`, kg of vapour a kg of moist air.
    pub specific_humidity: f64,
    /// Mixing ratio, `r = ε e / (p − e)`, kg of vapour a kg of dry air.
    pub mixing_ratio: f64,
    /// The mixture's gas constant, `p / (ρ T)`, J/(kg·K).
    pub gas_constant: f64,
}

/// The saturation vapour pressure at `temperature`: over water at and above freezing, over ice below.
#[must_use]
pub fn saturation_pressure(temperature: Kelvin) -> Pascals {
    let t = temperature.value() - FREEZING;
    let (a, b, c) = if t >= 0.0 { WATER } else { ICE };
    Pascals::new(a * kn_math::det::exp(b * t / (t + c)))
}

/// The temperature at which vapour at partial pressure `vapour` saturates: the Magnus form inverted,
/// `t = C x / (B − x)`, `x = ln(e / A)`, over water if that is at or above freezing, else over ice.
#[must_use]
pub fn dew_point(vapour: Pascals) -> Kelvin {
    let e = kn_math::det::max(vapour.value(), 1e-9);
    let over = |(a, b, c): (f64, f64, f64)| {
        let x = kn_math::det::ln(e / a);
        c * x / (b - x)
    };
    let water = over(WATER);
    let t = if water >= 0.0 { water } else { over(ICE) };
    Kelvin::ABSOLUTE_ZERO.saturating_add(DeltaKelvin::new(t + FREEZING))
}

/// Moist air at `temperature` and `pressure` with relative humidity `rh` (0 to 1, clamped), the vapour's pressure
/// `e = min(RH e_s, 0.99 p)`.
#[must_use]
pub fn moist_air(temperature: Kelvin, pressure: Pascals, rh: f64) -> MoistAir {
    let t = kn_math::det::max(temperature.value(), 1.0);
    let p = kn_math::det::max(pressure.value(), 1e-6);
    let e_s = saturation_pressure(temperature).value();
    let e = kn_math::det::min(kn_math::det::clamp(rh, 0.0, 1.0) * e_s, MOST_VAPOUR * p);
    let density = (p / (R_DRY * t)) * (1.0 - (1.0 - EPSILON) * e / p);
    MoistAir {
        density: KilogramsPerCubicMeter::new(density),
        vapour_pressure: Pascals::new(e),
        saturation_pressure: Pascals::new(e_s),
        dew_point: dew_point(Pascals::new(e)),
        specific_humidity: EPSILON * e / (p - (1.0 - EPSILON) * e),
        mixing_ratio: EPSILON * e / (p - e),
        gas_constant: p / (density * t),
    }
}

#[cfg(test)]
mod tests;
