//! A generator's protection against its own bus (`machines-electric.md` §4.3, §8.2): relays that read its terminals' voltage and
//! current as a generator protection relay does, and say when its breaker is to open.
//!
//! - **Reverse power** (ANSI device 32). A set whose engine has lost its fuel is turned by the others as a motor. Power into its
//!   terminals past a setting, for longer than a synchronising swing lasts, trips it (IEEE Std C37.102, *Guide for AC Generator
//!   Protection*, on motoring). It is set at half of what the engine takes to turn.
//! - **Loss of field** (device 40). A set that loses its excitation takes its magnetising current off the bus, sags it, and falls out of step.
//!   The impedance at its terminals goes to the machine's own, below the resistance axis: into a circle from half of `X′_d` down across
//!   `X_d` (C37.102's offset mho), and staying there trips it.
//! - **Out of step** (device 78). Once a machine's rotor passes a half turn against the rest it slips a pole, and goes on slipping. The impedance
//!   its relay sees, voltage over current out of its terminals, then crosses from the load's side to the other (Kundur, *Power
//!   System Stability and Control*, §13.5.3; C37.102's single blinder scheme): through a circle set about the machine and what is beyond
//!   it, and past one line and then another on either side of the reactance axis. A fault jumps there at once; a slip takes
//!   its time. It trips as it leaves by the far side, when the two ends come back together and the breaker has least to break.
//!   The lines stand where the two ends are 120° apart: `R = (X′_d + X_s) / 2 · tan 30°`.
//!
//! [`Bounds`] are its relays of voltage and frequency.
//!
//! The settings are per unit of the machine's own rating, and estimates in the ranges the guide gives.

use kn_math::Complex;
use kn_units::Seconds;

use super::machine::{SyncParams, forward};

mod bounds;
pub use bounds::{Bounds, Limits};

/// Why a generator's protection opened its breaker.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Trip {
    /// It was being turned as a motor.
    ReversePower,
    /// It had lost its field.
    LossOfField,
    /// It slipped a pole.
    OutOfStep,
    /// Its voltage went too high, or stayed high.
    OverVoltage,
    /// Its voltage stayed too low.
    UnderVoltage,
    /// It ran too fast.
    OverFrequency,
    /// It ran too slow for too long.
    UnderFrequency,
}

/// A generator protection relay's settings.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Settings {
    /// Power into its terminals that is too much, a share of its rating in VA, and for how long.
    pub reverse: (f64, Seconds),
    /// How long its impedance may lie in the loss-of-field circle.
    pub field: Seconds,
    /// The reactance beyond its terminals, per unit.
    pub beyond: f64,
    /// The least time a slip takes from one line to the other.
    pub crossing: Seconds,
}

impl Settings {
    /// A diesel set's: 2.5 % for 5 s, half a second without its field, a bus of sets like it, and 25 ms between the lines (slips up to
    /// 13 Hz).
    pub const DIESEL: Self = Self {
        reverse: (0.025, Seconds::new(5.0)),
        field: Seconds::new(0.5),
        beyond: 0.25,
        crossing: Seconds::new(0.025),
    };
}

/// Where the impedance it sees stands in a slip.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
enum Swing {
    /// Outside.
    #[default]
    Away,
    /// Between the lines for so long, s, having come in from the side given (its resistance's sign).
    Between(f64, f64),
}

/// A generator's protection relay.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Protection {
    settings: Settings,
    /// How long it has taken power, s.
    reversed: f64,
    /// How long its impedance has lain in the loss-of-field circle, s.
    unexcited: f64,
    swing: Swing,
    /// The resistance last seen outside the lines, its side.
    side: f64,
    tripped: Option<Trip>,
}

impl Protection {
    /// A relay of `settings`, not tripped.
    #[must_use]
    pub fn new(settings: Settings) -> Self {
        Self { settings, reversed: 0.0, unexcited: 0.0, swing: Swing::Away, side: 0.0, tripped: None }
    }

    /// Why it tripped, until [`Self::reset`].
    #[must_use]
    pub fn tripped(&self) -> Option<Trip> {
        self.tripped
    }

    /// Resets it.
    pub fn reset(&mut self) {
        *self = Self::new(self.settings);
    }

    /// Reads a step of `dt` of the generator of `params` with `voltages` at its terminals and `currents` out of them (phase
    /// phasors, RMS). Why its breaker is to open, from the step it trips on.
    pub fn step(
        &mut self,
        params: &SyncParams,
        (voltages, currents): (&[Complex; 3], &[Complex; 3]),
        dt: Seconds,
    ) -> Option<Trip> {
        if self.tripped.is_some() {
            return self.tripped;
        }
        let h = dt.value();
        let v = forward(voltages).scale(1.0 / params.phase_voltage());
        let i = forward(currents).scale(1.0 / params.base_current());
        let power = (v * i.conj()).re;
        let (most, time) = self.settings.reverse;
        self.reversed = if power < -most { self.reversed + h } else { 0.0 };
        self.unexcited = if unexcited(params, v, i) { self.unexcited + h } else { 0.0 };
        if self.reversed >= time.value() {
            self.tripped = Some(Trip::ReversePower);
        } else if self.unexcited >= self.settings.field.value() {
            self.tripped = Some(Trip::LossOfField);
        } else if self.slipped(params, v, i, h) {
            self.tripped = Some(Trip::OutOfStep);
        }
        self.tripped
    }

    /// Whether the impedance `v / i` has just crossed as a slipping machine's does.
    fn slipped(&mut self, params: &SyncParams, v: Complex, i: Complex, h: f64) -> bool {
        let (own, beyond) = (params.xd1, self.settings.beyond);
        let line = 0.5 * (own + beyond) / kn_math::det::sqrt(3.0);
        // Next to no current: an impedance far off, on the side it was.
        let Some(z) = impedance(v, i) else {
            self.swing = Swing::Away;
            return false;
        };
        // The circle, half as far again as the two ends: the machine's lies below the terminals, the rest's above.
        let (middle, radius) = (0.5 * (beyond - own), 0.75 * (own + beyond));
        let inside = z.re * z.re + (z.im - middle) * (z.im - middle) < radius * radius;
        if z.re.abs() < line && inside {
            self.swing = match self.swing {
                Swing::Away => Swing::Between(h, self.side),
                Swing::Between(t, from) => Swing::Between(t + h, from),
            };
            return false;
        }
        let out = z.re.signum();
        let was = core::mem::take(&mut self.swing);
        self.side = out;
        matches!(was, Swing::Between(t, from) if from * out < 0.0 && t >= self.settings.crossing.value())
    }
}

/// What the relay sees, `v / i`; `None` with next to no current.
fn impedance(v: Complex, i: Complex) -> Option<Complex> {
    let square = i.norm_sqr();
    (square >= 1e-6).then(|| (v * i.conj()).scale(1.0 / square))
}

/// Whether the impedance `v / i` lies in the loss-of-field circle.
fn unexcited(params: &SyncParams, v: Complex, i: Complex) -> bool {
    let Some(z) = impedance(v, i) else { return false };
    let radius = 0.5 * params.xd;
    let up = z.im + 0.5 * params.xd1 + radius;
    z.re * z.re + up * up < radius * radius
}

#[cfg(test)]
mod tests;
