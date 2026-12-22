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
//! - **Over-excitation limiter** ([`Avr::with_limiter`]): the field winding may be forced for a time the shorter the
//!   harder, `t = 33.75 s / (e² − 1)` with `e` the field over its rated one, the curve through IEEE C50.13's rotor
//!   field overloads (208 % for 10 s, 146 % for 30 s, 125 % for 60 s, 112 % for 120 s). It sums `e² − 1` and at the
//!   curve brings the ceiling down to the rated field until the winding has cooled as long.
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

/// What a field winding takes over its rated heating, s (IEEE C50.13's curve).
const FIELD_HEAT: f64 = 33.75;

/// An over-excitation limiter.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct Limiter {
    /// The rated field, per unit.
    rated: f64,
    /// `∫ (e² − 1) dt`, s.
    heat: f64,
    limiting: bool,
}

impl Limiter {
    fn step(&mut self, efd: f64, h: f64) {
        let e = efd / self.rated;
        self.heat = kn_math::det::clamp(self.heat + (e * e - 1.0) * h, 0.0, FIELD_HEAT);
        if self.heat >= FIELD_HEAT {
            self.limiting = true;
        } else if self.heat <= 0.0 {
            self.limiting = false;
        }
    }
}

/// A regulator and its exciter.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Avr {
    settings: AvrSettings,
    integral: f64,
    efd: f64,
    limiter: Option<Limiter>,
}

impl Avr {
    /// A regulator holding its field at `efd` (per unit) to start, its integrator primed to hold it there.
    #[must_use]
    pub fn new(settings: AvrSettings, efd: f64) -> Self {
        Self { settings, integral: efd, efd, limiter: None }
    }

    /// The same with an over-excitation limiter for a field of `rated` (per unit) at the set's rated load.
    #[must_use]
    pub fn with_limiter(self, rated: f64) -> Self {
        let rated = kn_math::det::max(rated, 1e-3);
        Self { limiter: Some(Limiter { rated, heat: 0.0, limiting: false }), ..self }
    }

    /// Whether its over-excitation limiter holds the field down.
    #[must_use]
    pub fn limiting(&self) -> bool {
        self.limiter.is_some_and(|l| l.limiting)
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
        self.step_sensing((v, v), q, nu, dt)
    }

    /// The same where its sensing leads read `v` with `fed` at the leads that power it: a broken sensing lead reads nothing
    /// while a shunt regulator is still fed.
    pub fn step_sensing(&mut self, (v, fed): (f64, f64), q: f64, nu: f64, dt: Seconds) -> f64 {
        let s = self.settings;
        let supply = match s.supply {
            Supply::Shunt => kn_math::det::max(fed, 0.0),
            Supply::Pmg => kn_math::det::max(nu, 0.0),
        };
        let ceiling = match self.limiter {
            Some(l) if l.limiting => kn_math::det::min(s.ceiling * supply, l.rated),
            _ => s.ceiling * supply,
        };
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
        if let Some(l) = &mut self.limiter {
            l.step(self.efd, h);
        }
        self.efd
    }
}

#[cfg(test)]
mod tests {
    use kn_units::Seconds;

    use super::{Avr, AvrSettings, Supply};

    /// A set held at half voltage by a fault its breaker does not clear, its field (2.5 per unit at rated load) forced
    /// by a PMG regulator to 1.46 and to 2.08 times rated: the limiter lets it for IEEE C50.13's 30 s and 10 s (2 %
    /// and the exciter's lag), then holds the rated field. The fault cleared, the field falls, the winding cools and
    /// the limiter lets go.
    #[test]
    fn the_limiter_gives_the_field_its_overload_time_and_no_more() {
        let dt = Seconds::new(1.0 / 240.0);
        for (force, seconds) in [(1.46, 30.0), (2.08, 10.0)] {
            let settings = AvrSettings {
                set: 1.0,
                kp: 20.0,
                ki: 10.0,
                droop: 0.0,
                knee: 0.95,
                ceiling: force * 2.5,
                exciter: Seconds::new(0.1),
                supply: Supply::Pmg,
            };
            let mut avr = Avr::new(settings, 2.5).with_limiter(2.5);
            let mut t = 0.0;
            while !avr.limiting() && t < 60.0 {
                avr.step(0.5, 0.0, 1.0, dt);
                t += dt.value();
            }
            assert!((t - seconds).abs() < 0.02 * seconds + 0.1, "{t} s at {force}, want {seconds}");
            for _ in 0..480 {
                avr.step(0.5, 0.0, 1.0, dt);
            }
            assert!((avr.efd() - 2.5).abs() < 1e-3, "held at {}", avr.efd());
            for _ in 0..240 * 60 {
                avr.step(1.0 + 0.05 * (avr.efd() - 1.0), 0.0, 1.0, dt);
            }
            assert!(!avr.limiting(), "still limiting at {}", avr.efd());
        }
    }
}
