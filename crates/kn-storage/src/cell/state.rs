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
//!
//! A lead-acid cell on charge takes it through a resistance that climbs as it fills, and gasses beside it
//! (`lead_acid::Condition`). Its voltage against its current is then a curve, solved each step; what a network is stamped with is
//! the straight line from its rest through where it stood last step, which never has it give charge while it is given it.

use super::Chemistry;
use super::ocv::{T_REF, fitted};
use super::spec::{CellSpec, Impedance};
use crate::lead_acid::{
    Condition, Kibam, OVER_DISCHARGE, THAW_MARGIN, THERMONEUTRAL, Wells, acceptance, freezing_point, given,
};

/// What one step of a cell did.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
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
    /// The current that splits water in a lead-acid cell, A.
    pub gassing: f64,
    /// The power the gas carries off, W.
    pub gas: f64,
}

/// What a cell's step begins from, worked out once for the network's stamp and the step after it: its line without a
/// short, its open-circuit voltage without hysteresis, its impedance and what its pairs keep of themselves over the step.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Start {
    pub(crate) line: (f64, f64),
    equilibrium: f64,
    impedance: Impedance,
    keeps: (f64, f64),
    /// How much faster it ages and leaks than at 25 °C.
    warm: f64,
}

/// What a temperature does to a cell of one spec, kept from one cell of a pack to the next: a pack at rest is all one
/// temperature.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Warmth {
    at: f64,
    slowing: f64,
    warm: f64,
}

impl Warmth {
    /// At `t` K.
    pub(crate) fn new(spec: &CellSpec, t: f64) -> Self {
        Self { at: t, slowing: spec.slowing(t), warm: kn_math::det::pow(2.0, (fitted(t) - T_REF) / 10.0) }
    }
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
    /// What ill use has done to it (lead-acid).
    pub(crate) condition: Condition,
    /// What it set against the current it was given last step, Ω, if it is a lead-acid cell on charge.
    charging: Option<f64>,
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
            condition: Condition::NEW,
            charging: None,
        }
    }

    /// Its capacity now, C.
    #[must_use]
    pub fn capacity(&self, spec: &CellSpec) -> f64 {
        spec.capacity.value() * self.capacity_scale * (1.0 - self.fade) * self.condition.active()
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

    /// Where a step of `dt` seconds begins, its line `(E_eq, R_eq)` in V and Ω.
    pub(crate) fn start(&self, spec: &CellSpec, dt: f64, warmth: &mut Warmth) -> Start {
        if warmth.at.to_bits() != self.temperature.to_bits() {
            *warmth = Warmth::new(spec, self.temperature);
        }
        let z = spec.slowed(warmth.slowing, self.scale() * self.thin(spec));
        let a1 = kn_math::det::exp(-dt / z.tau1);
        let a2 = kn_math::det::exp(-dt / z.tau2);
        let equilibrium = self.equilibrium(spec);
        let e = equilibrium + spec.hysteresis.value() * self.h - a1 * self.v1 - a2 * self.v2;
        let line = (e, z.r0 + z.r1 * (1.0 - a1) + z.r2 * (1.0 - a2));
        Start { line, equilibrium, impedance: z, keeps: (a1, a2), warm: warmth.warm }
    }

    /// Its resistances against its spec's: its spread, its age, and the plates it has left.
    fn scale(&self) -> f64 {
        self.resistance_scale * self.growth / kn_math::det::max(self.condition.active(), 1e-9)
    }

    /// How much more its resistances are for the acid its plates have used up.
    fn thin(&self, spec: &CellSpec) -> f64 {
        spec.wells.as_ref().map_or(1.0, |k| self.wells.thin(k))
    }

    /// Its rating, Ah, as made.
    fn amp_hours(&self, spec: &CellSpec) -> f64 {
        spec.capacity.to_amp_hours() * self.capacity_scale
    }

    /// Whether it carries nothing: frozen, or its plates all dry.
    pub(crate) fn open(&self) -> bool {
        self.frozen || self.condition.active() < 1e-3
    }

    /// A lead-acid cell given `amps` over a step of `dt`: its terminal voltage and its gassing current.
    fn charge(&self, spec: &CellSpec, wells: &Kibam, amps: f64, start: &Start) -> (f64, f64) {
        let ((e, r), z, thin) = (start.line, start.impedance, self.thin(spec));
        // The charge law's resistance is the whole of the cell's, cold and worn as its own is.
        let cold = z.r0 / (thin * kn_math::det::max(spec.r0.value(), f64::MIN_POSITIVE));
        let whole = acceptance(self.amp_hours(spec), self.wells.plates(wells)) * cold;
        let r = r + kn_math::det::max(whole - (z.r0 + z.r1 + z.r2), 0.0);
        // A short beside it: the same cell from a lower rest through a lower resistance.
        let k = 1.0 + r * self.short;
        given(self.amp_hours(spec), self.temperature, (e / k, r / k), amps)
    }

    /// The Thevenin line at its terminals over a step of `dt` seconds, `(E_eq, R_eq)` in V and Ω: its terminal
    /// voltage at the step's end is `E_eq − R_eq I` for a terminal current `I` (discharge positive).
    #[must_use]
    pub fn companion(&self, spec: &CellSpec, dt: f64) -> (f64, f64) {
        if self.open() {
            (0.0, f64::INFINITY)
        } else {
            self.terminals(&self.start(spec, dt, &mut Warmth::new(spec, self.temperature)))
        }
    }

    /// The line at the terminals of a cell that is not open, from its step's start.
    pub(crate) fn terminals(&self, start: &Start) -> (f64, f64) {
        let (e, r) = start.line;
        let k = 1.0 + r * self.short;
        (e / k, self.charging.unwrap_or(r / k))
    }

    /// What a sound lithium-ion cell is while it waits from `start` on: its line, and its equilibrium voltage V, its
    /// `T dU/dT` V and its leak A.
    pub(crate) fn waiting(&self, start: &Start, spec: &CellSpec) -> ((f64, f64), [f64; 3]) {
        let leak = spec.self_discharge * start.warm * kn_math::det::max(self.wells.total(), 0.0) * self.capacity(spec);
        (start.line, [start.equilibrium, self.temperature * spec.ocv.entropic(self.temperature), leak])
    }

    /// Takes `amps` more from it for `dt` seconds, lost to side reactions.
    pub(crate) fn lose(&mut self, spec: &CellSpec, amps: f64, dt: f64) {
        let q = self.capacity(spec);
        if q > 0.0 {
            self.wells.advance(spec.wells.as_ref(), amps / q, 0.0, dt);
        }
    }

    /// Whether nothing in it moves in less than seconds: sound, and no hotter than `warmest` K.
    pub(crate) fn calm(&self, warmest: f64) -> bool {
        self.temperature < warmest && self.short <= 0.0 && !self.open()
    }

    /// Advances it over `dt` seconds carrying `current` at its terminals (discharge positive).
    pub fn advance(&mut self, spec: &CellSpec, current: f64, dt: f64) -> Step {
        let start = self.start(spec, dt, &mut Warmth::new(spec, self.temperature));
        self.advance_from(&start, spec, current, dt)
    }

    /// Advances it from its step's `start`, which must be its own at this `dt` as it stands.
    pub(crate) fn advance_from(&mut self, start: &Start, spec: &CellSpec, current: f64, dt: f64) -> Step {
        let t = self.temperature;
        let warm = start.warm;
        if self.open() {
            if spec.wells.is_some() && !self.frozen {
                self.condition.step(self.wells.total(), warm, 0.0, dt);
            }
            return Step::default();
        }
        let given = spec.wells.as_ref().filter(|_| current < 0.0).map(|k| self.charge(spec, k, -current, start));
        self.charging = None;
        let (e_t, r_t) = self.terminals(start);
        let (terminal, gassing) = given.unwrap_or((e_t - r_t * current, 0.0));
        self.charging = given.map(|(v, _)| (v - e_t) / -current);
        let i = current + terminal * self.short + gassing;
        let u = start.equilibrium;
        let reversible = -i * t * spec.ocv.entropic(t);
        let heat =
            i * (u - terminal) + reversible + terminal * terminal * self.short + gassing * (terminal - THERMONEUTRAL);
        // Its pairs relax at their own rate, whatever acid its plates have used up.
        let (z, (a1, a2)) = if spec.wells.is_none() {
            (start.impedance, start.keeps)
        } else {
            let z = spec.impedance(t, self.scale());
            (z, (kn_math::det::exp(-dt / z.tau1), kn_math::det::exp(-dt / z.tau2)))
        };
        self.v1 = a1 * self.v1 + z.r1 * (1.0 - a1) * i;
        self.v2 = a2 * self.v2 + z.r2 * (1.0 - a2) * i;
        let q = self.capacity(spec);
        let mut drained = 0.0;
        if q > 0.0 {
            let stored = if i < 0.0 { i * spec.charge_efficiency } else { i };
            let leak = spec.self_discharge * warm * kn_math::det::max(self.wells.total(), 0.0);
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
        if spec.wells.is_some() {
            let split = kn_math::det::max(gassing, 0.0) * dt / (3600.0 * self.amp_hours(spec));
            self.condition.step(self.wells.total(), warm, split, dt);
        }
        let gas = gassing * THERMONEUTRAL;
        Step { terminal, current: i, heat, equilibrium: u, reversible, drained, gassing, gas }
    }

    /// What ill use has done to it (lead-acid).
    #[must_use]
    pub const fn condition(&self) -> Condition {
        self.condition
    }

    /// Tops it up with distilled water. A cracked case holds none.
    pub const fn top_up(&mut self) {
        if !self.condition.cracked {
            self.condition.water = 1.0;
        }
    }

    /// Cracks its case, as a blast in it does: its acid runs out.
    pub const fn crack(&mut self) {
        self.condition.cracked = true;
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
                self.condition.chill(self.wells.total(), t);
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

    /// Leaves it `share` of its charge, the rest used up inside it (its electrodes reacting: `lithium::runaway`).
    pub fn keep(&mut self, share: f64) {
        self.wells.available *= share;
        self.wells.bound *= share;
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
