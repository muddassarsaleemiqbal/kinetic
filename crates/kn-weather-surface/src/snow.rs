//! Snow on the ground (`weather-precip.md` §2.1 to §2.3). Fresh snow lands at Hedstrom & Pomeroy's (1998) density,
//! 67.92 + 51.25 e^(T/2.59) kg/m³ at or below 0 °C and 119.2 + 45 T up to 2 °C (at most 250). The pack settles under
//! its own weight with a viscosity that stiffens with cold and density, dρ/dt = ρ σ / η, η = 3.7 × 10⁶
//! e^(0.081 (273.15 − T) + 0.018 ρ) Pa·s (Anderson 1976, in the design's constants), σ the weight of half the pack. Net
//! energy into it first warms it to 0 °C, through its cold content c_ice SWE (273.15 − T), then melts it at Q / L_f
//! (Hock 2003); rain brings its own heat, ρ_w c_w R (T_rain − 273.15).

use kn_math::det;
use kn_units::{Kelvin, KilogramsPerCubicMeter, KilogramsPerSquareMeter, KilogramsPerSquareMeterSecond, Meters};
use kn_units::{Seconds, WattsPerSquareMeter};

use crate::ice::{FREEZING, FUSION, kelvin};

/// The specific heat of ice, J/(kg·K).
const ICE_HEAT: f64 = 2_100.0;

/// The specific heat of water, J/(kg·K).
const WATER_HEAT: f64 = 4_186.0;

/// Standard gravity, m/s².
pub(crate) const GRAVITY: f64 = 9.806_65;

/// The longest step compaction is integrated over, s.
pub(crate) const SETTLE_STEP: f64 = 600.0;

/// The density of snow falling in air at `air`: Hedstrom & Pomeroy (1998), warm wet snow capped at 250 kg/m³.
#[must_use]
pub fn fresh_density(air: Kelvin) -> KilogramsPerCubicMeter {
    let celsius = (air.value() - FREEZING).min(2.0);
    let density =
        if celsius <= 0.0 { 67.92 + 51.25 * det::exp(celsius / 2.59) } else { (119.2 + 45.0 * celsius).min(250.0) };
    KilogramsPerCubicMeter::new(density)
}

/// How stiffly snow at `temperature` and `density` settles, Pa·s (Anderson 1976).
pub(crate) fn viscosity(temperature: Kelvin, density: KilogramsPerCubicMeter) -> f64 {
    3.7e6 * det::exp(0.081 * (FREEZING - temperature.value()) + 0.018 * density.value())
}

/// The heat rain of `rate` at `temperature` brings to snow it falls on: ρ_w c_w R (T − 273.15).
#[must_use]
pub fn rain_heat(rate: KilogramsPerSquareMeterSecond, temperature: Kelvin) -> WattsPerSquareMeter {
    WattsPerSquareMeter::new(rate.value().max(0.0) * WATER_HEAT * (temperature.value() - FREEZING))
}

/// A snowpack, per area.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Snowpack {
    /// Its water equivalent.
    pub water: KilogramsPerSquareMeter,
    /// Its bulk density.
    pub density: KilogramsPerCubicMeter,
    /// Its mean temperature, at most 0 °C.
    pub temperature: Kelvin,
}

impl Default for Snowpack {
    fn default() -> Self {
        Self {
            water: KilogramsPerSquareMeter::new(0.0),
            density: KilogramsPerCubicMeter::new(100.0),
            temperature: kelvin(FREEZING),
        }
    }
}

impl Snowpack {
    /// Its depth.
    #[must_use]
    pub fn depth(&self) -> Meters {
        Meters::new(self.water.value() / self.density.value().max(1.0))
    }

    /// Snow of `rate` water equivalent falling for `dt` in air at `air`: the new layer at its fresh density, mixed in
    /// by mass and volume, at the air's temperature but never above 0 °C.
    pub fn fall(&mut self, rate: KilogramsPerSquareMeterSecond, air: Kelvin, dt: Seconds) {
        let added = rate.value().max(0.0) * dt.value().max(0.0);
        if added <= 0.0 {
            return;
        }
        let old = self.water.value();
        let depth = self.depth().value() + added / fresh_density(air).value();
        let total = old + added;
        let snow = air.value().min(FREEZING);
        self.temperature = kelvin((self.temperature.value() * old + snow * added) / total);
        self.water = KilogramsPerSquareMeter::new(total);
        self.density = KilogramsPerCubicMeter::new(total / depth);
    }

    /// The pack settling under its own weight for `dt` (Anderson 1976).
    pub fn settle(&mut self, dt: Seconds) {
        let stress = GRAVITY * self.water.value() / 2.0;
        let mut left = dt.value().max(0.0);
        while left > 0.0 && stress > 0.0 {
            let step = left.min(SETTLE_STEP);
            left -= step;
            let density = self.density.value();
            let stiff = viscosity(self.temperature, self.density);
            self.density = KilogramsPerCubicMeter::new(density * det::exp(stress / stiff * step));
        }
    }

    /// `net` energy into the pack for `dt`: it warms the pack to 0 °C, then melts it (Hock 2003); a loss cools it.
    /// Returns the meltwater.
    pub fn melt(&mut self, net: WattsPerSquareMeter, dt: Seconds) -> KilogramsPerSquareMeter {
        let water = self.water.value();
        if water <= 0.0 {
            return KilogramsPerSquareMeter::new(0.0);
        }
        let mut energy = net.value() * dt.value().max(0.0);
        let capacity = ICE_HEAT * water;
        let cold = capacity * (FREEZING - self.temperature.value());
        if energy < 0.0 || energy <= cold {
            self.temperature = kelvin((self.temperature.value() + energy / capacity).min(FREEZING));
            return KilogramsPerSquareMeter::new(0.0);
        }
        energy -= cold;
        self.temperature = kelvin(FREEZING);
        let melted = (energy / FUSION).min(water);
        self.water = KilogramsPerSquareMeter::new(water - melted);
        KilogramsPerSquareMeter::new(melted)
    }
}

#[cfg(test)]
mod tests;
