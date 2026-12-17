//! A brushless exciter and its automatic voltage regulator (`voltage_regulator`, `machines-electric.md` §4.3).
//!
//! The structure follows IEEE Std 421.5-2016's static and brushless types reduced to their parts that set a set's
//! steady regulation and its fault survival (the standard's ST1A and AC1A without their transient gain reduction,
//! saturation and rate feedback): a PI regulator on the sensed terminal voltage, the exciter as one lag `T_E`, and a
//! ceiling set by what powers the regulator.
//! - **Reference:** `V_ref = V_set − k_Q Q` (reactive droop, per unit on the set's rating, for sharing between sets in
//!   parallel), rolled off below a knee frequency in proportion to `f / f_knee` (the V/Hz characteristic that keeps an
//!   engine from stalling under a block load).
//! - **Ceiling** (`PLAN.md` §17.6a): a shunt regulator is powered from its own terminals, so its ceiling falls with the
//!   terminal voltage and a bolted fault starves it; a permanent-magnet pilot exciter (PMG) or auxiliary winding is
//!   powered from the shaft, so its ceiling follows speed alone and holds the field through a fault.
//! - **Sensing:** whatever voltage it is handed. A broken sensing lead hands it nothing, and it drives the field to its
//!   ceiling, as a real one does.
//!
//! Its integrator stops at the ceiling and the floor (conditional integration, so it does not wind up).

use kn_units::Seconds;

/// What powers a regulator, which sets its ceiling.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Supply {
    /// From the generator's own terminals: the ceiling follows the terminal voltage.
    Shunt,
    /// A permanent-magnet pilot exciter or auxiliary winding: the ceiling follows the shaft's speed.
    Pmg,
}

/// A regulator's settings, per unit on its generator's rating.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct AvrSettings {
    /// The voltage set point.
    pub set: f64,
    /// Proportional gain, per unit field per unit voltage error.
    pub kp: f64,
    /// Integral gain, per unit field per unit error per second.
    pub ki: f64,
    /// Reactive droop `k_Q`: the set point's fall per unit of reactive power.
    pub droop: f64,
    /// The knee below which the set point falls with frequency, per unit of rated.
    pub knee: f64,
    /// The field's ceiling at full supply, per unit.
    pub ceiling: f64,
    /// The exciter's time constant.
    pub exciter: Seconds,
    /// What powers it.
    pub supply: Supply,
}

/// A regulator and its exciter.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Avr {
    settings: AvrSettings,
    integral: f64,
    efd: f64,
}

impl Avr {
    /// A regulator holding its field at `efd` (per unit) to start, its integrator primed to hold it there.
    #[must_use]
    pub fn new(settings: AvrSettings, efd: f64) -> Self {
        Self { settings, integral: efd, efd }
    }

    /// The field voltage now, per unit.
    #[must_use]
    pub fn efd(&self) -> f64 {
        self.efd
    }

    /// Its settings, to change.
    pub fn settings_mut(&mut self) -> &mut AvrSettings {
        &mut self.settings
    }

    /// The reference at reactive power `q` and frequency `nu` (both per unit).
    #[must_use]
    pub fn reference(&self, q: f64, nu: f64) -> f64 {
        let s = &self.settings;
        let roll = if nu < s.knee && s.knee > 0.0 { kn_math::det::max(nu, 0.0) / s.knee } else { 1.0 };
        (s.set - s.droop * q) * roll
    }

    /// Steps it over `dt` with sensed terminal voltage `v`, reactive output `q` and speed `nu` (all per unit), and
    /// returns the field voltage.
    pub fn step(&mut self, v: f64, q: f64, nu: f64, dt: Seconds) -> f64 {
        let s = self.settings;
        let supply = match s.supply {
            Supply::Shunt => kn_math::det::max(v, 0.0),
            Supply::Pmg => kn_math::det::max(nu, 0.0),
        };
        let ceiling = s.ceiling * supply;
        let error = self.reference(q, nu) - v;
        let h = dt.value();
        let trial = self.integral + s.ki * error * h;
        let raw = s.kp * error + trial;
        // Conditional integration: hold the integrator while the output is pinned and the error pushes it further.
        let pinned = (raw > ceiling && error > 0.0) || (raw < 0.0 && error < 0.0);
        if !pinned {
            self.integral = trial;
        }
        let command = kn_math::det::clamp(s.kp * error + self.integral, 0.0, kn_math::det::max(ceiling, 0.0));
        let t = s.exciter.value();
        self.efd = if t > 0.0 { command + (self.efd - command) * kn_math::det::exp(-h / t) } else { command };
        self.efd
    }
}
