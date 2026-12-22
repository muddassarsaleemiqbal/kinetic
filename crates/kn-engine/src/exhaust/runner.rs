//! The metal the exhaust runs through before its catalysts (`machines-engines.md` §4, `PLAN.md` §21.2a): a manifold or a
//! pipe that takes the gas's heat, keeps it a while and loses it to the air round it.
//!
//! - **From the gas:** `Nu = 0.07 Re^(3/4)`, which holds for the pulsing flow of intakes and exhausts alike (Depcik and
//!   Assanis, SAE 2002-01-0372), over the length of the run, so the gas leaves it as `T_w + (T_g − T_w) e^(−h A / (ṁ c_p))`.
//! - **To the air:** `5.7 + 3.8 v` W/(m²·K) (Jürges' flat plate, as in McAdams 1954) and its glow, `ε σ (T⁴ − T_a⁴)`.
//!
//! So a cold engine's catalysts wait for the pipe before them, and a manifold under load goes red: iron shows from 798 K in the
//! dark (Draper, 1847), and nobody has to say when.

use core::f64::consts::PI;

use kn_math::det;

use crate::gas::CP_EXHAUST;

/// The Stefan–Boltzmann constant, W/(m²·K⁴).
const SIGMA: f64 = 5.670_374e-8;
/// Rusty iron's emissivity.
const RUSTY: f64 = 0.8;
/// Iron's heat, J/(kg·K), at some 600 K.
const IRON: f64 = 560.0;
/// Its density, kg/m³.
const DENSE: f64 = 7_600.0;
/// The Prandtl number of exhaust gas.
pub(super) const PRANDTL: f64 = 0.7;
/// The temperature a body begins to show its glow at in the dark, K.
pub const DRAPER: f64 = 798.0;

/// Exhaust gas's viscosity at `t` K, Pa·s: air's 1.85e-5 at 300 K, by the 0.7th power.
pub(super) fn viscosity(t: f64) -> f64 {
    1.85e-5 * det::pow(t.max(100.0) / 300.0, 0.7)
}

/// A manifold or a pipe of an exhaust.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Runner {
    /// Its bore, m.
    pub bore: f64,
    /// Its surface inside and outside, m².
    pub skin: [f64; 2],
    /// Its mass, kg.
    pub mass: f64,
    /// Its metal's temperature, K.
    pub metal: f64,
}

impl Runner {
    /// The cast manifold of an engine of `litres` that turns at `rated` rad/s at most, at `t` K: its gas goes by at 130 m/s
    /// and 1,000 K at full breath, over 0.06 m² inside and 0.09 outside of 5 kg on two litres (estimates of usual practice).
    #[must_use]
    pub fn manifold(litres: f64, rated: f64, t: f64) -> Self {
        let (size, flow) = (0.5 * litres, 1e-3 * litres * rated / (4.0 * PI) * 1_000.0 / 330.0);
        let skin = det::pow(size, 2.0 / 3.0);
        Self {
            bore: det::sqrt(4.0 * flow / (PI * 130.0)),
            skin: [0.06 * skin, 0.09 * skin],
            mass: 5.0 * size,
            metal: t,
        }
    }

    /// A steel pipe `length` m long, of `bore` and `wall` m, at `t` K.
    #[must_use]
    pub fn pipe(bore: f64, length: f64, wall: f64, t: f64) -> Self {
        let skin = [bore, bore + 2.0 * wall].map(|d| PI * d * length);
        Self { bore, skin, mass: DENSE * PI * (bore + wall) * wall * length, metal: t }
    }

    /// The share of the gas's heat over the metal's that `flow` kg/s at `t` K gives it on its way through.
    fn takes(&self, flow: f64, t: f64) -> f64 {
        let mu = viscosity(t);
        let reynolds = 4.0 * flow / (PI * self.bore.max(1e-6) * mu);
        let h = 0.07 * det::pow(reynolds, 0.75) * CP_EXHAUST * mu / PRANDTL / self.bore.max(1e-6);
        1.0 - det::exp(-h * self.skin[0] / (flow * CP_EXHAUST))
    }

    /// `dt` s with `flow` kg/s of gas at `gas` K through it, in air at `air` K that goes by at `wind` m/s; the gas's temperature as
    /// it leaves, K.
    pub fn step(&mut self, flow: f64, gas: f64, (air, wind): (f64, f64), dt: f64) -> f64 {
        let taken = if flow > 1e-9 { self.takes(flow, gas) } else { 0.0 };
        let from = taken * flow.max(0.0) * CP_EXHAUST;
        let (t, still) = (self.metal, 5.7 + 3.8 * wind.abs());
        let cubed = 4.0 * RUSTY * SIGMA * t * t * t;
        let glows = RUSTY * SIGMA * (t * t * t * t - air * air * air * air);
        // Its glow is taken along its slope, so the step holds however long it is.
        let gives = from * (gas - t) - self.skin[1] * (still * (t - air) + glows);
        self.metal += dt * gives / (self.mass * IRON + dt * (from + self.skin[1] * (still + cubed)));
        gas + taken * (self.metal - gas)
    }

    /// Whether it shows red in the dark.
    #[must_use]
    pub const fn glows(&self) -> bool {
        self.metal > DRAPER
    }
}

#[cfg(test)]
mod tests;
