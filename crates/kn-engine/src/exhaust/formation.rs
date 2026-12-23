//! What a cycle makes, per kilogram of fuel.
//!
//! ```text
//! soot = s₀ (1 + k_s max(0, 1.4 − λ)² / max(λ, 0.35)²)       (black smoke rises steeply below λ ≈ 1.4)
//! NOx  = e₀ exp((T_f − 2,700 K) / 214 K)                      (thermal NO's steep rise with the flame's temperature)
//! T_f  = T_u + (2,012 K − 0.38 (T_u − 298 K)) · 15.5 / (1 + 14.5 / o)
//! ```
//!
//! A spray burns where its fuel meets just the air it needs, so its flame is as hot at a tenth of the load as at all of it: `T_f` is
//! the stoichiometric flame's, from the hottest the charge still unburned gets (`T_u`), in a charge with a share `o` of clean air's
//! oxygen. The cylinder's mean temperature, which this law used to read, falls with the load, and gave a thirtieth of the NOx a real
//! engine makes at a tenth of it. A spark engine's charge burns as it is mixed: the air past what it needs cools its flame, and
//! past the fuel's share there is little oxygen left to make NO from.
//!
//! The shapes follow Heywood 2018, §11.5 (soot rises sharply as the overall `λ` falls toward the smoke limit, near
//! 1.3–1.5 for a DI diesel) and §11.2 (Zeldovich NO grows exponentially with burned-gas temperature). `e₀` is fitted to
//! a Caterpillar C9's test sheet (DM8501, 250 kW at 1,800 rpm: 11.3 to 18.8 g/kg from a tenth of the load to all of it), which this
//! follows within a quarter; the sheet's particulates, 0.5 to 1.2 g/kg, are where `s₀` = 1 g/kg came from an estimate. The flame's
//! line (2,310 K from 298 K, 0.62 K more for each kelvin of the charge's), its 214 K, `k_s` 400 and the rich side's fall are
//! **estimates**. White smoke is the unburnt fuel while the exhaust is under 500 K (it condenses); blue smoke is oil mist carried
//! with the blow-by, 1 % of its mass (an estimate).

use kn_math::det;

/// Soot per fuel when lean, kg/kg.
const SOOT_LEAN: f64 = 1e-3;
/// The rise toward the smoke limit.
const SOOT_RISE: f64 = 400.0;
/// NOx per fuel from a 2,700 K flame, kg/kg.
const NOX_BASE: f64 = 12.6e-3;
/// How much air its fuel needs, kg/kg.
const NEEDS: f64 = 14.5;
/// How far on the rich side of `λ` = 1 a spark engine's NOx falls to 1/e.
const RICH: f64 = 0.11;
/// The exhaust temperature below which unburnt fuel shows as white smoke, K.
pub const WHITE: f64 = 500.0;
/// Oil mist carried with the blow-by, kg/kg.
pub const OIL_MIST: f64 = 0.01;

/// Soot per kilogram of fuel at `lambda`.
#[must_use]
pub fn soot_index(lambda: f64) -> f64 {
    let rich = (1.4 - lambda).max(0.0);
    let l = lambda.max(0.35);
    SOOT_LEAN * (1.0 + SOOT_RISE * rich * rich / (l * l))
}

/// The same for a spark engine's, whose fuel has met its air before it burns: next to none until the mixture is so rich that some of it finds
/// no oxygen at all, a seventh over (Heywood 2018, §11.5.1: a premixed flame soots past a carbon to oxygen ratio of about a half; its
/// steepness and the little it makes otherwise are **estimates**).
#[must_use]
pub fn spark_soot_index(lambda: f64) -> f64 {
    let rich = (0.85 - lambda).max(0.0) / 0.25;
    1e-5 + 6e-3 * rich * rich
}

/// A flame's temperature, K, that burns its fuel with just the air it needs, from a charge at `fresh` K with the share `oxygen` of
/// clean air's oxygen.
#[must_use]
pub fn flame(fresh: f64, oxygen: f64) -> f64 {
    let clean = 2012.0 - 0.38 * (fresh - 298.0);
    fresh + clean * (1.0 + NEEDS) / (1.0 + NEEDS / oxygen.clamp(0.05, 1.0))
}

/// NOx (as NO₂) per kilogram of a diesel's fuel: its unburned charge got to `fresh` K, `spent` the share of its charge that is
/// exhaust with no air left in it. Its fuel meets just the air it needs, whatever `lambda` the whole charge has.
#[must_use]
pub fn nox_index(fresh: f64, _lambda: f64, spent: f64) -> f64 {
    let oxygen = 1.0 - spent.clamp(0.0, 1.0);
    NOX_BASE * det::exp((flame(fresh, oxygen) - 2700.0) / 214.0)
}

/// The same for a spark engine's, whose charge burns as it is mixed.
#[must_use]
pub fn spark_nox_index(fresh: f64, lambda: f64, spent: f64) -> f64 {
    let share = (1.0 - spent.clamp(0.0, 1.0)) / lambda.max(1.0);
    let rich = (1.0 - lambda).max(0.0) / RICH;
    NOX_BASE * det::exp((flame(fresh, share) - 2700.0) / 214.0 - rich)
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
    /// The air its engine burned over what its fuel needed: what an oxygen sensor reads.
    pub lambda: f64,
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
