//! Black ice and glaze (`weather-precip.md` §2.4). Water on a surface freezes below its freezing point as far as the
//! surface's stored cold allows, its latent heat warming the surface back toward that point; ice above it melts the
//! same way. Road salt lowers the freezing point by 0.66 K per percent of sodium chloride in the water, the slope of
//! the CRC Handbook's freezing points of NaCl solutions up to 10 %, to the design's 10 K practical limit; as the film
//! freezes the salt stays in the brine, which lowers its freezing point further. Freezing rain is rain on a surface
//! below that point: it joins the film and freezes there. On a wire, glaze grows by Jones's (1998) freezing-rain model.

use kn_math::det;
use kn_units::{JoulesPerSquareMeterKelvin, Kelvin, KilogramsPerSquareMeter, KilogramsPerSquareMeterSecond};
use kn_units::{Meters, MetersPerSecond, Seconds};

use crate::film::Film;

/// 0 °C in kelvin.
pub const FREEZING: f64 = 273.15;

/// A temperature of `value` kelvin, absolute zero if negative or not a number.
pub(crate) fn kelvin(value: f64) -> Kelvin {
    Kelvin::new(value).unwrap_or(Kelvin::ABSOLUTE_ZERO)
}

/// The latent heat of fusion, J/kg.
pub const FUSION: f64 = 3.34e5;

/// The freezing point's fall per percent of salt in the water, K.
const PER_PERCENT: f64 = 0.66;

/// The deepest the salt lowers the freezing point, K (`weather-precip.md` §2.4).
const DEEPEST: f64 = 10.0;

impl Film {
    /// The film's freezing point: 0 °C less 0.66 K per percent of salt in its water, at most 10 K less.
    #[must_use]
    pub fn freezing_point(&self) -> Kelvin {
        let salt = self.salt.value().max(0.0);
        let total = salt + self.water.value().max(0.0);
        let percent = if total > 0.0 { 100.0 * salt / total } else { 0.0 };
        kelvin(FREEZING - (PER_PERCENT * percent).min(DEEPEST))
    }

    /// Freezes water or melts ice on a surface at `skin` holding `storage` of heat per kelvin, until what is left liquid stands
    /// at its own freezing point or nothing is left to change; returns the skin's temperature after the latent heat.
    pub fn settle(&mut self, skin: Kelvin, storage: JoulesPerSquareMeterKelvin) -> Kelvin {
        let storage = storage.value().max(1.0);
        let (water, ice) = (self.water.value(), self.ice.value());
        let all = water + ice;
        if all <= 0.0 {
            return skin;
        }
        let left = self.liquid(skin.value(), storage).clamp(0.0, all);
        self.water = KilogramsPerSquareMeter::new(left);
        self.ice = KilogramsPerSquareMeter::new(all - left);
        kelvin(skin.value() + (water - left) * FUSION / storage)
    }

    /// The water that ends liquid, kg/m², were there ice and water enough: where the skin, warmed from `skin` by the latent
    /// heat of what froze, `c (T − T_s) = L (w_0 − w)`, is at the brine's freezing point, `T = T_0 − a S / (S + w)` for `a` 66 K.
    /// In `u = S + w` that is `L u² + (c (T_0 − T_s) − L (w_0 + S)) u − c a S = 0`, whose one positive root it is. (Passes that
    /// each froze at the last one's freezing point went past it and back: a salted road in a hard frost froze whole and
    /// thawed again every step.)
    fn liquid(&self, skin: f64, storage: f64) -> f64 {
        let (water, salt) = (self.water.value().max(0.0), self.salt.value().max(0.0));
        let fall = 100.0 * PER_PERCENT * salt;
        let half = 0.5 * (storage * (FREEZING - skin) / FUSION - water - salt);
        let root = det::sqrt(half * half + storage * fall / FUSION);
        // The root that adds, so that nothing cancels.
        let u = if half > 0.0 { storage * fall / FUSION / (half + root) } else { root - half };
        if fall > DEEPEST * u {
            // Stronger than the salt's deepest.
            return water - storage * (FREEZING - DEEPEST - skin) / FUSION;
        }
        u - salt
    }
}

/// The density of glaze in Jones's model, kg/m³.
const GLAZE: f64 = 900.0;

/// The radial glaze that freezing rain of `rate` builds on a wire in `wind` over `time`: Jones (1998),
/// R_eq = (N / (ρ_i π)) √((P ρ_w)² + (3.6 V W)²), with P in mm/h, the liquid water in the air W = 0.067 P^0.846 g/m³,
/// ρ_i 0.9 g/cm³ and N in hours; uniform ice of that thickness weighs what the wire caught.
#[must_use]
pub fn wire_glaze(rate: KilogramsPerSquareMeterSecond, wind: MetersPerSecond, time: Seconds) -> Meters {
    let rain = rate.value().max(0.0) * 3600.0;
    let water_in_air = 0.067 * det::pow(rain, 0.846);
    let swept = 3.6 * wind.value().abs() * water_in_air;
    let hours = time.value().max(0.0) / 3600.0;
    let millimetres = hours * 1000.0 / (GLAZE * core::f64::consts::PI) * det::hypot(rain, swept);
    Meters::new(millimetres / 1000.0)
}

#[cfg(test)]
mod tests;
