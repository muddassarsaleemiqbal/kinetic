//! One cell's state and its exact step: the two RC pairs by zero-order hold, the charge counted (or moved between the
//! lead-acid wells exactly), the hysteresis decayed exactly, and the heat it makes.
//!
//! Over a step `Δt` of constant current each RC pair moves exactly as `V_k ← a_k V_k + R_k (1 − a_k) I` with
//! `a_k = exp(−Δt/τ_k)` (Plett, *Battery Management Systems*, vol. 1, 2015, §2.10), so the terminal voltage at the
//! step's end is `E_eq − R_eq I` with `E_eq = OCV + M h − a_1 V_1 − a_2 V_2` and `R_eq = R_0 + R_1 (1 − a_1) + R_2
//! (1 − a_2)`: a straight line a network can stamp, exact at any step length.
//!
//! The heat is Bernardi, Pawlikowski & Newman's ("A general energy balance for battery systems", *J. Electrochem.
//! Soc.* 132(1), 1985): `Q = I (U − V) − I T dU/dT`, discharge positive, plus an internal short's `V² G_s`.

use super::Chemistry;
use super::ocv::{T_REF, fitted};
use super::spec::CellSpec;
use crate::lead_acid::{OVER_DISCHARGE, THAW_MARGIN, Wells, freezing_point};

/// What one step of a cell did.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Step {
    /// The terminal voltage at the step's end, V.
    pub terminal: f64,
    /// The current through the chemistry, A (discharge positive; with a short, more than the terminals carry).
    pub current: f64,
    /// The heat it made, W, over the step.
    pub heat: f64,
    /// Its equilibrium (open-circuit, without hysteresis) voltage over the step, V: `E_oc`, so `E_oc · current` is the
    /// power its chemistry gave.
    pub equilibrium: f64,
    /// Of `heat`, the reversible (entropic) part `−I T dU/dT`, W.
    pub reversible: f64,
    /// The rate its charge fell, A: the current through its chemistry less what a charge loses to side reactions
    /// (its charge efficiency), plus its self-discharge.
    pub drained: f64,
}

/// One cell's state.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Cell {
    /// Its charge: the state of charge, or the lead-acid wells as fractions of their full charge.
    pub(crate) wells: Wells,
    /// The RC pairs' voltages, V.
    pub(crate) v1: f64,
    pub(crate) v2: f64,
    /// The hysteresis state, −1 to 1.
    pub(crate) h: f64,
    /// Its temperature, K.
    pub(crate) temperature: f64,
    /// Its own capacity and resistance against its spec's (manufacturing spread).
    pub(crate) capacity_scale: f64,
    pub(crate) resistance_scale: f64,
    /// The capacity it has lost with age (a fraction), and its resistance's growth (a factor, 1 new).
    pub(crate) fade: f64,
    pub(crate) growth: f64,
    /// The conductance of an internal short, S (0 for none).
    pub(crate) short: f64,
    /// Whether its electrolyte is frozen (lead-acid): it carries no current.
    pub(crate) frozen: bool,
}

impl Cell {
    /// A new cell of `spec`, fully charged and at rest at temperature `t` (K).
    #[must_use]
    pub fn new(spec: &CellSpec, t: f64) -> Self {
        Self {
            wells: Wells::full(spec.wells.as_ref()),
            v1: 0.0,
            v2: 0.0,
            h: 0.0,
            temperature: t,
            capacity_scale: 1.0,
            resistance_scale: 1.0,
            fade: 0.0,
            growth: 1.0,
            short: 0.0,
            frozen: false,
        }
    }

    /// Its capacity now, C.
    #[must_use]
    pub fn capacity(&self, spec: &CellSpec) -> f64 {
        spec.capacity.value() * self.capacity_scale * (1.0 - self.fade)
    }

    /// Its state of charge, 0 to 1.
    #[must_use]
    pub fn state_of_charge(&self) -> f64 {
        self.wells.total()
    }

    /// Its open-circuit voltage without hysteresis, V: the table at its charge, less a lead-acid cell's knee.
    fn equilibrium(&self, spec: &CellSpec) -> f64 {
        let Some(k) = spec.wells.as_ref() else {
            // A counted cell driven past empty falls linearly to zero over its over-discharge, never reversing
            // (`machines-storage.md` §6.3's knee).
            let z = self.wells.total();
            let v = spec.ocv.volts(z, self.temperature);
            return if z < 0.0 { v * kn_math::det::max(1.0 + z / OVER_DISCHARGE, 0.0) } else { v };
        };
        spec.ocv.volts(self.wells.plates(k), self.temperature) - self.wells.knee(k, self.temperature)
    }

    /// Its open-circuit voltage with its hysteresis, V.
    #[must_use]
    pub fn open_circuit(&self, spec: &CellSpec) -> f64 {
        self.equilibrium(spec) + spec.hysteresis.value() * self.h
    }

    /// Whether its charge is spent: a counted cell at zero, a lead-acid cell with its available well at its floor.
    #[must_use]
    pub fn exhausted(&self, spec: &CellSpec) -> bool {
        spec.wells.as_ref().map_or(self.wells.total() <= 0.0, |k| self.wells.level(k, self.temperature) <= 0.0)
    }

    /// The Thevenin line of its chemistry over a step of `dt` seconds, `(E_eq, R_eq)` in V and Ω, without a short.
    fn line(&self, spec: &CellSpec, dt: f64) -> (f64, f64) {
        let z = spec.impedance(self.temperature, self.resistance_scale * self.growth);
        let a1 = kn_math::det::exp(-dt / z.tau1);
        let a2 = kn_math::det::exp(-dt / z.tau2);
        let e = self.open_circuit(spec) - a1 * self.v1 - a2 * self.v2;
        (e, z.r0 + z.r1 * (1.0 - a1) + z.r2 * (1.0 - a2))
    }

    /// The Thevenin line at its terminals over a step of `dt` seconds, `(E_eq, R_eq)` in V and Ω: its terminal
    /// voltage at the step's end is `E_eq − R_eq I` for a terminal current `I` (discharge positive).
    #[must_use]
    pub fn companion(&self, spec: &CellSpec, dt: f64) -> (f64, f64) {
        if self.frozen {
            return (0.0, f64::INFINITY);
        }
        let (e, r) = self.line(spec, dt);
        let k = 1.0 + r * self.short;
        (e / k, r / k)
    }

    /// Advances it over `dt` seconds carrying `current` at its terminals (discharge positive).
    pub fn advance(&mut self, spec: &CellSpec, current: f64, dt: f64) -> Step {
        if self.frozen {
            return Step { terminal: 0.0, current: 0.0, heat: 0.0, equilibrium: 0.0, reversible: 0.0, drained: 0.0 };
        }
        let (e_t, r_t) = self.companion(spec, dt);
        let terminal = e_t - r_t * current;
        let i = current + terminal * self.short;
        let t = self.temperature;
        let u = self.equilibrium(spec);
        let reversible = -i * t * spec.ocv.entropic(t);
        let heat = i * (u - terminal) + reversible + terminal * terminal * self.short;
        let z = spec.impedance(t, self.resistance_scale * self.growth);
        let a1 = kn_math::det::exp(-dt / z.tau1);
        let a2 = kn_math::det::exp(-dt / z.tau2);
        self.v1 = a1 * self.v1 + z.r1 * (1.0 - a1) * i;
        self.v2 = a2 * self.v2 + z.r2 * (1.0 - a2) * i;
        let q = self.capacity(spec);
        let mut drained = 0.0;
        if q > 0.0 {
            let stored = if i < 0.0 { i * spec.charge_efficiency } else { i };
            let leak = spec.self_discharge
                * kn_math::det::pow(2.0, (fitted(t) - T_REF) / 10.0)
                * kn_math::det::max(self.wells.total(), 0.0);
            let reference = spec.capacity.value() * self.capacity_scale;
            self.wells.advance(spec.wells.as_ref(), stored / q + leak, i / reference, dt);
            drained = stored + leak * q;
        }
        let rate = kn_math::det::max(spec.hysteresis_rate * i.abs() / kn_math::det::max(q, f64::MIN_POSITIVE), 0.0);
        let s = if i > 0.0 {
            -1.0
        } else if i < 0.0 {
            1.0
        } else {
            0.0
        };
        self.h = s + (self.h - s) * kn_math::det::exp(-rate * dt);
        Step { terminal, current: i, heat, equilibrium: u, reversible, drained }
    }

    /// Its temperature, K.
    #[must_use]
    pub const fn temperature(&self) -> f64 {
        self.temperature
    }

    /// Sets its temperature, K (from its pack's heat, or a network's node). A lead-acid cell's electrolyte freezes
    /// below its freezing point and thaws [`THAW_MARGIN`] above it.
    pub fn set_temperature(&mut self, spec: &CellSpec, t: f64) {
        self.temperature = t;
        if spec.chemistry == Chemistry::LeadAcid {
            let point = freezing_point(self.wells.total());
            if t < point {
                self.frozen = true;
            } else if t > point + THAW_MARGIN {
                self.frozen = false;
            }
        }
    }

    /// Whether its electrolyte is frozen.
    #[must_use]
    pub const fn frozen(&self) -> bool {
        self.frozen
    }

    /// Sets its state of charge, 0 to 1, at rest (its wells level).
    pub fn set_state_of_charge(&mut self, spec: &CellSpec, z: f64) {
        self.wells = Wells::at(spec.wells.as_ref(), kn_math::det::clamp(z, 0.0, 1.0));
    }

    /// Gives it a manufacturing spread: its capacity and resistance as fractions of its spec's.
    pub const fn set_spread(&mut self, capacity: f64, resistance: f64) {
        self.capacity_scale = capacity;
        self.resistance_scale = resistance;
    }

    /// Sets its age: its capacity `fade` (a fraction lost) and its resistance `growth` (a factor, 1 new).
    pub fn set_ageing(&mut self, fade: f64, growth: f64) {
        self.fade = fade;
        self.growth = growth;
    }

    /// Its capacity fade and resistance growth.
    #[must_use]
    pub const fn ageing(&self) -> (f64, f64) {
        (self.fade, self.growth)
    }

    /// Puts an internal short of `ohms` across it (a nail, a crush), or takes it away with infinity.
    pub fn set_short(&mut self, ohms: f64) {
        self.short = if ohms.is_finite() && ohms > 0.0 { 1.0 / ohms } else { 0.0 };
    }

    /// The RC pairs' voltages, V.
    #[must_use]
    pub const fn polarisation(&self) -> (f64, f64) {
        (self.v1, self.v2)
    }

    /// The hysteresis state, −1 to 1.
    #[must_use]
    pub const fn hysteresis(&self) -> f64 {
        self.h
    }
}
