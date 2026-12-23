//! Brake fluid boiling in a hot caliper: the fluid's superheat over its wet boiling point ([`kn_wear::BrakeFluid`])
//! boils off water, which stands as a vapour pocket in the caliper's [`Volume`] until pressure condenses it, so the
//! pedal pushes fluid into the pocket and the clamp pressure stays at the vapour's pressure (a vapour lock).
//!
//! The superheat's sensible heat, ρ V c_p ΔT, boils water at its latent heat h_fg = 2.257 MJ/kg (at 100 °C; steam
//! tables), up to the water the fluid holds. The vapour's pressure at T follows Clausius–Clapeyron from the fluid's
//! own boiling point at one atmosphere, p_sat = p_atm exp((h_fg M / R)(1/T_b − 1/T)), and its density the ideal gas,
//! ρ_v = p_sat M / (R T) (Çengel & Boles, *Thermodynamics*, ch. 3 and 12).

use kn_net_core::{Handle, Network};
use kn_net_fluid::Volume;
use kn_units::{CubicMeters, JoulesPerKilogramKelvin, Kelvin, KilogramsPerCubicMeter, Pascals};
use kn_wear::BrakeFluid;

/// Water's latent heat of evaporation at 100 °C, J/kg.
const LATENT: f64 = 2.257e6;

/// Water's molar mass, kg/mol.
const MOLAR: f64 = 0.018_015;

/// The molar gas constant, J/(mol·K).
const GAS: f64 = 8.314_462_618;

/// A standard atmosphere, Pa.
const ATMOSPHERE: f64 = 101_325.0;

/// The fluid in one caliper.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct VapourLock {
    /// The fluid's water and grade.
    pub fluid: BrakeFluid,
    /// The caliper's volume element.
    volume: Handle<Volume>,
    /// The fluid in the caliper.
    pub liquid: CubicMeters,
    /// The fluid's density.
    pub density: KilogramsPerCubicMeter,
    /// The fluid's specific heat.
    pub specific_heat: JoulesPerKilogramKelvin,
}

impl VapourLock {
    /// A caliper's fluid at its volume element.
    #[must_use]
    pub const fn new(fluid: BrakeFluid, volume: Handle<Volume>, liquid: CubicMeters) -> Self {
        Self {
            fluid,
            volume,
            liquid,
            density: KilogramsPerCubicMeter::new(1050.0),
            specific_heat: JoulesPerKilogramKelvin::new(2400.0),
        }
    }

    /// The vapour's gauge pressure at this temperature: where the pocket condenses.
    #[must_use]
    pub fn saturation(&self, temperature: Kelvin) -> Pascals {
        let boiling = self.fluid.boiling_point().value().max(1.0);
        let inverse = 1.0 / boiling - 1.0 / temperature.value().max(1.0);
        Pascals::new(ATMOSPHERE * kn_math::det::exp(LATENT * MOLAR / GAS * inverse) - ATMOSPHERE)
    }

    /// The vapour pocket at this temperature: none below the boiling point.
    #[must_use]
    pub fn pocket(&self, temperature: Kelvin) -> CubicMeters {
        let superheat = self.fluid.superheat(temperature).value();
        if superheat <= 0.0 {
            return CubicMeters::new(0.0);
        }
        let mass = self.density.value() * self.liquid.value();
        let boiled = (mass * self.specific_heat.value() * superheat / LATENT).min(self.fluid.water * mass);
        let absolute = self.saturation(temperature).value() + ATMOSPHERE;
        let vapour_density = absolute * MOLAR / (GAS * temperature.value());
        CubicMeters::new(boiled / vapour_density)
    }

    /// Sets the caliper's vapour pocket for its fluid at this temperature, before a network step: at most the room its
    /// liquid had, past which the steam goes up the pipe as bubbles.
    pub fn sample(&self, net: &mut Network<f64>, temperature: Kelvin) {
        let (pocket, saturation) = (self.pocket(temperature), self.saturation(temperature));
        if let Some(volume) = net.get_mut(self.volume) {
            volume.set_vapour(CubicMeters::new(pocket.value().min(self.liquid.value())), saturation);
        }
    }
}
