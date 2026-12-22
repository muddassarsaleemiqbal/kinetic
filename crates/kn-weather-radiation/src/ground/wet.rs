//! Dew and hoarfrost (`weather-radiation.md` §3.4). Vapour moves between the air and a surface at the rate heat does,
//! scaled by the Lewis relation with Le = 1: ṁ = (h / c_p)(q_air − q_sat(T_s)) (Incropera & DeWitt 2011, §6.7;
//! Monteith & Unsworth 2013, ch. 13). Below 0 °C it deposits as hoarfrost and the surface saturates over ice; above,
//! as dew. A wet surface dries the same way. A film of water below 0 °C freezes into ice and ice or frost above it
//! melts, each with the skin's own heat, so the energy balances.

use kn_units::{Kelvin, KilogramsPerSquareMeter};

use super::column::Surroundings;
use crate::moist::{saturation, saturation_ice, saturation_ice_slope, saturation_slope, specific, specific_slope};

/// 0 °C in kelvin.
const FREEZING: f64 = 273.15;

/// The specific heat of air at constant pressure, J/(kg·K).
const SPECIFIC_HEAT: f64 = 1_005.0;

/// The latent heat of vaporisation at 0 °C, J/kg.
const VAPORISATION: f64 = 2.501e6;

/// The latent heat of sublimation, J/kg.
const SUBLIMATION: f64 = 2.834e6;

/// The latent heat of fusion, J/kg.
const FUSION: f64 = 3.34e5;

/// The water on a surface, per area.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Wetness {
    /// Liquid water: dew, melt or rain.
    pub water: KilogramsPerSquareMeter,
    /// Ice frozen from the film: black ice.
    pub ice: KilogramsPerSquareMeter,
    /// Hoarfrost deposited from the air.
    pub frost: KilogramsPerSquareMeter,
}

impl Wetness {
    /// All the water held, in any phase.
    #[must_use]
    pub fn total(&self) -> KilogramsPerSquareMeter {
        KilogramsPerSquareMeter::new(self.water.value() + self.ice.value() + self.frost.value())
    }

    /// Adds `mass` kg/m² from the air, as frost when `frozen` and as dew otherwise, or dries −`mass`, ice and frost
    /// first when `frozen` and water first otherwise. Returns the mass that could not dry because none was left,
    /// whose latent heat the step counted and the skin must have back.
    pub(crate) fn exchange(&mut self, mass: f64, frozen: bool) -> f64 {
        if mass >= 0.0 {
            let store = if frozen { &mut self.frost } else { &mut self.water };
            *store = KilogramsPerSquareMeter::new(store.value() + mass);
            return 0.0;
        }
        let mut wanted = -mass;
        let order = if frozen {
            [&mut self.frost, &mut self.ice, &mut self.water]
        } else {
            [&mut self.water, &mut self.frost, &mut self.ice]
        };
        for store in order {
            let taken = wanted.min(store.value().max(0.0));
            *store = KilogramsPerSquareMeter::new(store.value() - taken);
            wanted -= taken;
        }
        wanted
    }

    /// Freezes the film or melts ice and frost at a skin of `temperature` and heat capacity `storage` J/(m²·K), as far
    /// as the skin's heat past 0 °C allows, and moves the skin by the latent heat.
    pub(crate) fn settle(&mut self, temperature: &mut f64, storage: f64) {
        let room = (*temperature - FREEZING).abs() * storage / FUSION;
        if *temperature < FREEZING {
            let frozen = self.water.value().max(0.0).min(room);
            self.water = KilogramsPerSquareMeter::new(self.water.value() - frozen);
            self.ice = KilogramsPerSquareMeter::new(self.ice.value() + frozen);
            *temperature += frozen * FUSION / storage;
        } else {
            let from_frost = self.frost.value().max(0.0).min(room);
            let from_ice = self.ice.value().max(0.0).min(room - from_frost);
            self.frost = KilogramsPerSquareMeter::new(self.frost.value() - from_frost);
            self.ice = KilogramsPerSquareMeter::new(self.ice.value() - from_ice);
            self.water = KilogramsPerSquareMeter::new(self.water.value() + from_frost + from_ice);
            *temperature -= (from_frost + from_ice) * FUSION / storage;
        }
    }
}

/// The latent exchange over one step, linearised at the skin's starting temperature T₀: ṁ(T) = rate − slope (T − T₀),
/// kg/(m²·s), positive onto the surface.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct Latent {
    /// The latent heat of the phase change, J/kg.
    pub heat: f64,
    /// ṁ at T₀.
    rate: f64,
    /// −dṁ/dT.
    slope: f64,
    /// Whether the skin starts at or below 0 °C.
    pub frozen: bool,
}

impl Latent {
    /// The exchange at a skin of temperature `top` K with convective coefficient `h` W/(m²·K): none when the air is
    /// drier than the skin and nothing is there to dry.
    pub(crate) fn at(top: f64, around: &Surroundings, h: f64, wet: &Wetness) -> Self {
        let frozen = top <= FREEZING;
        let Some(skin) = Kelvin::new(top) else { return Self::default() };
        let (pressure, mass) = (around.pressure, h / SPECIFIC_HEAT);
        let (vapour, slope) = if frozen {
            (saturation_ice(skin), saturation_ice_slope(skin))
        } else {
            (saturation(skin), saturation_slope(skin))
        };
        let rate = mass * (specific(around.vapour, pressure) - specific(vapour, pressure));
        if rate <= 0.0 && wet.total().value() <= 0.0 {
            return Self { frozen, ..Self::default() };
        }
        let heat = if frozen { SUBLIMATION } else { VAPORISATION };
        Self { heat, rate, slope: mass * specific_slope(vapour, pressure) * slope, frozen }
    }

    /// The vapour flux onto the surface at skin temperature `now` for a step that started at `start`.
    pub(crate) fn mass(&self, start: f64, now: f64) -> f64 {
        self.rate - self.slope * (now - start)
    }

    /// Its conductance on the skin's row, W/(m²·K).
    pub(crate) fn conductance(&self) -> f64 {
        self.heat * self.slope
    }

    /// Its constant on the skin's row at the starting temperature `start`, W/m².
    pub(crate) fn constant(&self, start: f64) -> f64 {
        self.heat * (self.rate + self.slope * start)
    }
}
