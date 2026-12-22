//! The exhaust where it leaves the pipe (`PLAN.md` §21.2a, `machines-engines.md` §4): how fast, in what pulses, how much light its
//! smoke stops across the mouth, and the steam that shows in cold or damp air.
//!
//! - **Heat:** the pipe and silencer lose theirs to the air, `T = Tₐ + (Tₑ − Tₐ) e^(−UA / ṁ c_p)`, much of it at idle and little at
//!   full load.
//! - **Speed:** the flow through the mouth at its own density, `v = ṁ / (ρ A)`.
//! - **Pulses:** the cylinders empty one after another, `N` times a cycle, so what goes into the silencer comes and goes whole. The silencer's
//!   gas smooths it as a vessel behind an orifice does, by `1 / √(1 + (2π f τ)²)`, with `τ = 2 V Δp / (γ p Q)` for its room `V`, the
//!   drop `Δp` over its way out and the flow `Q`: an idling engine puffs, one at full load blows a steady jet.
//! - **Smoke:** Beer and Lambert's law over the mouth's width with 8.7 m²/g for soot (Mulholland and Croarkin, *Fire and Materials* 24,
//!   2000) and `3 / (ρ d)` for drops of oil and fuel, a micrometre across (an estimate; each stops twice its own shadow: van de
//!   Hulst, *Light Scattering by Small Particles*, 1957, §8.2).
//! - **Steam:** [`super::steam`].

use core::f64::consts::PI;

use kn_math::det;

use super::Emissions;
use super::steam::{Steam, vapour};
use crate::gas::{CP_EXHAUST, GAMMA_EXHAUST, R};

/// Soot's extinction, m²/kg.
const SOOT: f64 = 8_700.0;
/// A micrometre's drops of oil or fuel, m²/kg.
const DROPS: f64 = 3.0 / (850.0 * 1e-6);

/// The air outside.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Outside {
    /// Its pressure, Pa.
    pub pressure: f64,
    /// Its temperature, K.
    pub temperature: f64,
    /// Its relative humidity, 0 to 1.
    pub humidity: f64,
}

/// A tailpipe or a stack.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Mouth {
    /// Its bore, m.
    pub bore: f64,
    /// The room in its silencer, m³.
    pub silencer: f64,
    /// The drop over the silencer's way out, in dynamic heads of the gas in the mouth.
    pub loss: f64,
    /// The pipe's and the silencer's conductance to the air, W/K.
    pub skin: f64,
}

/// What comes out of a mouth.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Breath {
    /// Its mean speed, m/s.
    pub speed: f64,
    /// Its density, kg/m³.
    pub density: f64,
    /// Its temperature, K.
    pub temperature: f64,
    /// The pulses a second, and how much of the speed comes and goes with them, 0 to 1.
    pub pulses: (f64, f64),
    /// The share of the light that soot stops across the mouth, and that drops of fuel and of oil stop.
    pub smoke: [f64; 3],
    /// Its steam, if any shows.
    pub steam: Option<Steam>,
}

impl Mouth {
    /// The pipe and silencer of an engine of `litres` that turns at `rated` rad/s at most: its gas at 700 K leaves at 40 m/s at full
    /// breath, and its silencer holds four times its swept volume; its skin
    /// loses 8 W/(m²·K) from 1.5 m² on two litres (estimates of usual practice).
    #[must_use]
    pub fn sized(litres: f64, rated: f64) -> Self {
        let swept = litres * 1e-3;
        let flow = 2.0 * swept * rated / (4.0 * PI) * 700.0 / 330.0;
        Self {
            bore: det::sqrt(4.0 * flow / (PI * 40.0)),
            silencer: 4.0 * swept,
            loss: 12.0,
            skin: 12.0 * det::pow(0.5 * litres, 2.0 / 3.0),
        }
    }

    /// The mouth's area, m².
    #[must_use]
    pub fn area(&self) -> f64 {
        0.25 * PI * self.bore * self.bore
    }

    /// What leaves it of `gas`, from an engine that fires `fires` times a second, into `air`.
    #[must_use]
    pub fn breathe(&self, gas: &Emissions, fires: f64, air: &Outside) -> Breath {
        let carries = gas.flow.max(1e-9) * CP_EXHAUST;
        let temperature =
            air.temperature + (gas.temperature.max(1.0) - air.temperature) * det::exp(-self.skin / carries);
        let density = air.pressure / (R * temperature);
        let flow = gas.flow.max(0.0) / density.max(1e-9);
        let speed = flow / self.area().max(1e-9);
        let drop = 0.5 * density * speed * speed * (1.0 + self.loss);
        let lag = if flow > 0.0 { 2.0 * self.silencer * drop / (GAMMA_EXHAUST * air.pressure * flow) } else { 0.0 };
        let swing = 2.0 * PI * fires.max(0.0) * lag;
        let puffs = if flow > 0.0 { 1.0 / det::sqrt(1.0 + swing * swing) } else { 0.0 };
        let dark = |kg: f64, stops: f64| {
            if flow > 0.0 { 1.0 - det::exp(-stops * kg.max(0.0) / flow * self.bore) } else { 0.0 }
        };
        let own = vapour(air) + if gas.flow > 0.0 { (gas.water + gas.steam).max(0.0) / gas.flow } else { 0.0 };
        Breath {
            speed,
            density,
            temperature,
            pulses: (fires.max(0.0), puffs),
            smoke: [dark(gas.black, SOOT), dark(gas.white, DROPS), dark(gas.blue, DROPS)],
            steam: if gas.flow > 0.0 { Steam::of((temperature, own, density), self.bore, air) } else { None },
        }
    }
}

#[cfg(test)]
mod tests;
