//! A drive's DC link: its capacitor, what feeds it, a braking chopper and the overvoltage trip.
//!
//! The capacitor (`C dV/dt = I_in − I_inverter − I_chopper`) is stepped by backward Euler with the inverter's current
//! `P / V` taken at the step's start, its feed and chopper implicit (solved by bisection: its residual is monotone).
//! Its feed is one of:
//! - a six-pulse diode rectifier from the supply, whose no-load output is `3√2/π V_LL` = 1.3505 `V_LL` (Mohan, Undeland
//!   & Robbins, *Power Electronics*, 3rd ed., §5.6), behind a resistance standing for its commutation and source drop;
//!   it conducts only forward, so power the motor returns charges the capacitor;
//! - a battery behind its internal resistance, which takes current both ways (a traction inverter's link);
//! - nothing (the battery's contactor open).
//!
//! The chopper switches a braking resistor across the link between its off- and on-voltages far faster than a step,
//! so over a step it is its resistor at a duty rising across that band. At the trip voltage the inverter trips: it
//! stops drawing or returning power until reset, and on the step it trips it returns only what brought the link there.
//! What the inverter's diodes rectify while it is off (`pmsm::coasting`) charges the link tripped or not.

use kn_units::{Farads, Ohms, Seconds, Volts, Watts};

/// What feeds a DC link.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Feed {
    /// A diode rectifier from a supply of this line-to-line voltage, behind this resistance.
    Rectifier(Volts, Ohms),
    /// A battery of this EMF behind its resistance.
    Battery(Volts, Ohms),
    /// Nothing.
    None,
}

/// A braking chopper: its resistor, its duty rising from nothing at `off` to full at `on`.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Chopper {
    /// The braking resistor.
    pub resistor: Ohms,
    /// The voltage at which it is fully on.
    pub on: Volts,
    /// The voltage below which it is off.
    pub off: Volts,
}

/// A DC link.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct DcLink {
    capacitance: Farads,
    /// What feeds it.
    pub feed: Feed,
    chopper: Option<Chopper>,
    trip: Volts,
    tripped: bool,
    voltage: f64,
    fed: f64,
    braked: f64,
    accepted: f64,
}

/// The no-load output of a six-pulse diode rectifier per volt of line-to-line supply, `3√2/π`.
pub const SIX_PULSE: f64 = 3.0 * core::f64::consts::SQRT_2 / core::f64::consts::PI;

impl DcLink {
    /// A link of `capacitance` fed by `feed`, tripping above `trip`, charged to `voltage`.
    #[must_use]
    pub fn new(capacitance: Farads, feed: Feed, trip: Volts, voltage: Volts) -> Self {
        Self {
            capacitance,
            feed,
            chopper: None,
            trip,
            tripped: false,
            voltage: voltage.value(),
            fed: 0.0,
            braked: 0.0,
            accepted: 1.0,
        }
    }

    /// The same with a braking chopper.
    #[must_use]
    pub fn with_chopper(mut self, chopper: Chopper) -> Self {
        self.chopper = Some(chopper);
        self
    }

    /// Fits a braking chopper, or takes it off: a burnt-out resistor is none.
    pub const fn set_chopper(&mut self, chopper: Option<Chopper>) {
        self.chopper = chopper;
    }

    /// Its braking chopper, if it has one.
    #[must_use]
    pub const fn chopper(&self) -> Option<&Chopper> {
        self.chopper.as_ref()
    }

    /// Its voltage.
    #[must_use]
    pub fn voltage(&self) -> Volts {
        Volts::new(self.voltage)
    }

    /// Whether the inverter has tripped on overvoltage.
    #[must_use]
    pub fn tripped(&self) -> bool {
        self.tripped
    }

    /// Resets the trip.
    pub fn reset(&mut self) {
        self.tripped = false;
    }

    /// Drains it for `dt` through the resistor `through` an inverter switches across it once its pack is off, with nothing
    /// feeding it: `V e^(−t / R C)`.
    pub fn discharge(&mut self, through: Ohms, dt: Seconds) {
        let tau = kn_math::det::max(through.value() * self.capacitance.value(), 1e-12);
        self.voltage *= kn_math::det::exp(-dt.value() / tau);
    }

    /// The power its feed gave it over the last step (negative: into a battery).
    #[must_use]
    pub fn fed(&self) -> Watts {
        Watts::new(self.fed)
    }

    /// The share of the inverter's power for the last step that the link took: 1, or less on the step it tripped,
    /// when the inverter stopped as the link reached its trip voltage.
    #[must_use]
    pub fn accepted(&self) -> f64 {
        self.accepted
    }

    /// The power its chopper burnt over the last step.
    #[must_use]
    pub fn braked(&self) -> Watts {
        Watts::new(self.braked)
    }

    /// The feed's EMF and conductance, and whether it may conduct backwards.
    fn source(&self) -> Option<(f64, f64, bool)> {
        match self.feed {
            Feed::Rectifier(v, r) => Some((SIX_PULSE * v.value(), 1.0 / kn_math::det::max(r.value(), 1e-9), false)),
            Feed::Battery(v, r) => Some((v.value(), 1.0 / kn_math::det::max(r.value(), 1e-9), true)),
            Feed::None => None,
        }
    }

    /// The feed's current into the link at `v`.
    fn feed_current(&self, v: f64) -> f64 {
        match self.source() {
            Some((e, g, both)) if both || v < e => g * (e - v),
            _ => 0.0,
        }
    }

    /// The chopper's mean current at `v`: its resistor's current times its duty, which rises linearly across the
    /// band from its off-voltage to its on-voltage (the mean of a hysteresis chopper switching far faster than a step).
    fn chopper_current(&self, v: f64) -> f64 {
        self.chopper.map_or(0.0, |ch| {
            let band = kn_math::det::max(ch.on.value() - ch.off.value(), 1e-9);
            let duty = kn_math::det::clamp((v - ch.off.value()) / band, 0.0, 1.0);
            duty * v / kn_math::det::max(ch.resistor.value(), 1e-9)
        })
    }

    /// The link's voltage at the end of a step of `h` from `v0` with the inverter drawing current `drawn(v)`, which does not
    /// fall as `v` rises: backward Euler, `C (v − v0)/h = I_feed(v) − drawn(v) − I_chopper(v)`, whose residual rises with
    /// `v` (the feed's current falls, the chopper's rises), so bisection finds its one root, to the last bit in 64 halvings.
    fn solve(&self, drawn: impl Fn(f64) -> f64, h: f64, v0: f64) -> f64 {
        let c = self.capacitance.value() / h;
        let residual = |v: f64| c * (v - v0) - self.feed_current(v) + drawn(v) + self.chopper_current(v);
        let mut hi = kn_math::det::max(v0, 1.0);
        let mut grow = 0;
        while residual(hi) < 0.0 && grow < 64 {
            hi *= 2.0;
            grow += 1;
        }
        let mut lo = 0.0;
        if residual(lo) >= 0.0 {
            hi = lo;
        }
        for _ in 0..64 {
            let mid = 0.5 * (lo + hi);
            if residual(mid) < 0.0 {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        0.5 * (lo + hi)
    }

    /// Steps the link over `dt` with the inverter drawing `power` from it (negative: returning it), its current
    /// `P / V` at the step's start. A tripped inverter draws nothing. One that would charge the link past its trip
    /// voltage within the step trips there: the link takes the share of its power that brings it to the trip voltage
    /// (`accepted`), since a step is far longer than a link's rise under full regeneration.
    pub fn step(&mut self, power: Watts, dt: Seconds) {
        let h = kn_math::det::max(dt.value(), 1e-12);
        let v0 = self.voltage;
        let trip = self.trip.value();
        let drawn = if self.tripped { 0.0 } else { power.value() / kn_math::det::max(v0, 1.0) };
        let mut v = self.solve(|_| drawn, h, v0);
        self.accepted = if self.tripped { 0.0 } else { 1.0 };
        if !self.tripped && v >= trip && drawn < 0.0 {
            let alone = self.solve(|_| 0.0, h, v0);
            if alone >= trip {
                self.accepted = 0.0;
                v = alone;
            } else {
                // The link's end voltage rises with the share taken; bisect for the share that ends it at the trip.
                let (mut lo, mut hi) = (0.0, 1.0);
                for _ in 0..64 {
                    let mid = 0.5 * (lo + hi);
                    if self.solve(|_| mid * drawn, h, v0) < trip {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                self.accepted = hi;
                v = self.solve(|_| hi * drawn, h, v0);
            }
        }
        self.ends(v);
    }

    /// Steps the link over `dt` with its inverter off and the machine behind its diodes: `rectified(v)` is the current, A,
    /// they give a link at `v`, falling as it rises, to nothing at once where they stop. The current the link took over the
    /// step, from its own charge: on a step that ends where they stop, the mean of it.
    pub(crate) fn rectify(&mut self, rectified: impl Fn(f64) -> f64, dt: Seconds) -> f64 {
        let h = kn_math::det::max(dt.value(), 1e-12);
        let v0 = self.voltage;
        let v = self.solve(|v| -rectified(v), h, v0);
        self.accepted = 1.0;
        self.ends(v);
        let took = self.capacitance.value() * (v - v0) / h - self.feed_current(v) + self.chopper_current(v);
        kn_math::det::max(took, 0.0)
    }

    /// Ends a step at `v`.
    fn ends(&mut self, v: f64) {
        self.fed = self.feed_current(v) * v;
        self.braked = self.chopper_current(v) * v;
        self.voltage = v;
        if v >= self.trip.value() {
            self.tripped = true;
        }
    }
}

#[cfg(test)]
#[path = "dc_link_tests.rs"]
mod tests;
