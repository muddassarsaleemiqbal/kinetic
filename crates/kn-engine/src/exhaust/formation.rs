//! What a cycle makes, per kilogram of fuel.
//!
//! ```text
//! soot = s₀ (1 + k_s max(0, 1.4 − λ)² / max(λ, 0.35)²)       (black smoke rises steeply below λ ≈ 1.4)
//! NOx  = e₀ exp((T_max − 2,400 K) / 250 K)                    (thermal NO's steep rise with the flame temperature)
//! ```
//!
//! The shapes follow Heywood 2018, §11.5 (soot rises sharply as the overall `λ` falls toward the smoke limit, near
//! 1.3–1.5 for a DI diesel) and §11.2 (Zeldovich NO grows exponentially with burned-gas temperature). The
//! coefficients (`s₀` 1 g/kg, `k_s` 400, `e₀` 30 g/kg) are **estimates** that give a Tier 3-class engine about
//! 0.2 g/kWh of soot when lean, ten times that at the smoke limit, and NOx of order 5 g/kWh; no published fit is in
//! hand. White smoke is the unburnt fuel while the exhaust is under 500 K (it condenses); blue smoke is oil mist carried
//! with the blow-by, 1 % of its mass (an estimate).

use kn_math::det;

/// Soot per fuel when lean, kg/kg.
const SOOT_LEAN: f64 = 1e-3;
/// The rise toward the smoke limit.
const SOOT_RISE: f64 = 400.0;
/// NOx per fuel at a 2,400 K peak, kg/kg.
const NOX_BASE: f64 = 30e-3;
/// The exhaust temperature below which unburnt fuel shows as white smoke, K.
pub const WHITE: f64 = 500.0;
/// The water a kilogram of diesel fuel burns to, and one of petrol, kg: from their hydrogen, 13.1 and 13.6 % (light
/// diesel is CH₁.₈ and petrol CH₁.₈₇: Heywood 2018, table D.4).
pub const WATER: (f64, f64) = (1.17, 1.21);
/// Oil mist carried with the blow-by, kg/kg.
pub const OIL_MIST: f64 = 0.01;

/// Soot per kilogram of fuel at `lambda`.
#[must_use]
pub fn soot_index(lambda: f64) -> f64 {
    let rich = (1.4 - lambda).max(0.0);
    let l = lambda.max(0.35);
    SOOT_LEAN * (1.0 + SOOT_RISE * rich * rich / (l * l))
}

/// NOx (as NO₂) per kilogram of fuel at the cycle's peak temperature `t_max` (K).
#[must_use]
pub fn nox_index(t_max: f64) -> f64 {
    NOX_BASE * det::exp(((t_max - 2400.0) / 250.0).min(10.0))
}

/// The engine's exhaust over a step: flows in kg/s.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Emissions {
    /// Exhaust mass flow.
    pub flow: f64,
    /// Its temperature, K.
    pub temperature: f64,
    /// Its oxygen mass fraction.
    pub oxygen: f64,
    /// Soot.
    pub soot: f64,
    /// Unburnt fuel (hydrocarbons and CO, as fuel).
    pub unburnt: f64,
    /// NOx, as NO₂.
    pub nox: f64,
    /// Water, as vapour: what the fuel burnt to and coolant past a failed gasket, over the charge's own.
    pub water: f64,
    /// Black smoke, smoothed over the cycles (the soot a smoke meter reads).
    pub black: f64,
    /// White smoke, smoothed.
    pub white: f64,
    /// Blue smoke (oil), smoothed.
    pub blue: f64,
    /// Steam from coolant that got into the cylinders, smoothed: thick and white at any heat of the pipe.
    pub steam: f64,
}
