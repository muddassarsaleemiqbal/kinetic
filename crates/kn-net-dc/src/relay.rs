//! An electromechanical relay: a coil (its resistance and inductance, `V = R i + L di/dt`) whose current pulls in an
//! armature that closes a contact. It pulls in once the coil has carried at least its pull-in current for its
//! operate time, and drops out once it has carried less than its drop-out current for its release time (IEC 61810-1,
//! clause 3: operate and release values and times). The contact's state moves at the step's end, so it acts from the
//! next step, as the armature's travel takes time.
//!
//! The coil's law is integrated exactly for the step's voltage held through it (the zero-order-hold discretisation
//! of a linear system; Franklin, Powell and Workman, *Digital Control of Dynamic Systems*, 3rd ed., section 4.3):
//! `i₁ = i₀ e + (V / R)(1 − e)`, `e = exp(−R Δt / L)`. Its time constant, 2.35 ms for an automotive coil, is shorter
//! than a 4.17 ms step, and backward Euler, `i₁ = (V + (L/Δt) i₀) / (R + L/Δt)`, put the first step's current at
//! 95.6 mA where the coil carries 124.2 mA, and closed the contact a whole step late (issue #50). The time the
//! current crosses a threshold within a step is found from the same exponential, so the operate and release times
//! count from the crossing, not from the step's end.

use kn_units::{Amps, Henries, Ohms, Seconds, Volts};

use kn_net_core::stamp::{at, conductance, line, whole};
use kn_net_core::{Branch, Ctx, Element, Line, Node};

/// A relay. Terminals: coil +, coil −, contact a, contact b (normally open).
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Relay {
    terminals: [Node; 4],
    coil: Ohms,
    inductance: Henries,
    pull_in: f64,
    drop_out: f64,
    operate: f64,
    release: f64,
    contact: Ohms,
    closed: bool,
    /// Whether its contacts have welded shut: closed whatever the coil does.
    #[serde(default)]
    welded: bool,
    /// How long the coil has been past the threshold that would move the armature, s.
    timer: f64,
    coil_current: Amps,
    contact_current: Amps,
}

impl Relay {
    /// A 12 V automotive relay (ISO 7588-1 form): an 85 Ω, 0.2 H coil (141 mA at 12 V) that pulls in at 75 % of
    /// that and drops out at 20 %, operates in 5 ms and releases in 3 ms, with a 5 mΩ contact, open.
    #[must_use]
    pub fn automotive(terminals: [Node; 4]) -> Self {
        let rated = 12.0 / 85.0;
        Self {
            terminals,
            coil: Ohms::new(85.0),
            inductance: Henries::new(0.2),
            pull_in: 0.75 * rated,
            drop_out: 0.2 * rated,
            operate: 5e-3,
            release: 3e-3,
            contact: Ohms::new(5e-3),
            closed: false,
            welded: false,
            timer: 0.0,
            coil_current: Amps::ZERO,
            contact_current: Amps::ZERO,
        }
    }

    /// The coil's decay over a step, `e = exp(−R Δt / L)`.
    fn decay(&self, ctx: &Ctx) -> f64 {
        let l = self.inductance.value();
        if l > 0.0 { libm::exp(-self.coil.value() * ctx.dt.value() / l) } else { 0.0 }
    }

    /// The coil's current at the step's end for `volts` across it, and its conductance (see the module).
    fn coil_branch(&self, ctx: &Ctx, volts: f64) -> (f64, f64) {
        let e = self.decay(ctx);
        let g = (1.0 - e) / self.coil.value();
        (g * volts + e * self.coil_current.value(), g)
    }

    /// How long before the step's end the coil's current, going from `from` to `to` along its exponential towards
    /// `to_end = V/R`, crossed `threshold`: the whole step if it was past it from the start.
    fn time_past(&self, dt: f64, (from, to, settle): (f64, f64, f64), threshold: f64, rising: bool) -> f64 {
        let past = |i: f64| if rising { i >= threshold } else { i < threshold };
        if past(from) || !past(to) {
            return dt;
        }
        // i(t) = settle + (from − settle) e^(−t/τ): solved for the threshold.
        let ratio = (threshold - settle) / (from - settle);
        let tau = self.inductance.value() / self.coil.value();
        if !(ratio > 0.0 && ratio <= 1.0 && tau > 0.0) {
            return dt;
        }
        let crossed = -tau * libm::log(ratio);
        kn_math::det::clamp(dt - crossed, 0.0, dt)
    }

    fn contact_conductance(&self) -> f64 {
        if self.closed { 1.0 / self.contact.value() } else { 0.0 }
    }

    /// Sets the closed contact's resistance, as its contacts erode.
    pub fn set_contact(&mut self, contact: Ohms) {
        self.contact = Ohms::new(contact.value().max(1e-9));
    }

    /// The closed contact's resistance.
    #[must_use]
    pub fn contact(&self) -> Ohms {
        self.contact
    }

    /// Welds its contacts shut, as closing into more than its making capacity does: they stay closed from the next
    /// step whatever the coil does.
    pub fn weld(&mut self) {
        self.welded = true;
        self.closed = true;
    }

    /// Whether its contacts have welded shut.
    #[must_use]
    pub fn welded(&self) -> bool {
        self.welded
    }

    /// Whether its contact is closed.
    #[must_use]
    pub fn closed(&self) -> bool {
        self.closed
    }

    /// The coil's current at the last commit.
    #[must_use]
    pub fn coil_current(&self) -> Amps {
        self.coil_current
    }

    /// The contact's current, a to b, at the last commit.
    #[must_use]
    pub fn contact_current(&self) -> Amps {
        self.contact_current
    }

    /// Its operate time.
    #[must_use]
    pub fn operate_time(&self) -> Seconds {
        Seconds::new(self.operate)
    }

    /// The coil voltage it is rated for.
    #[must_use]
    pub fn rated(&self) -> Volts {
        Volts::new(12.0)
    }
}

impl Element<f64> for Relay {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    // Its coil and its contact: the contact's state moves only at the commit.
    fn branches(&self) -> &[Branch] {
        &[Branch::Pair(0, 1), Branch::Pair(2, 3)]
    }

    fn eval(&self, ctx: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        whole(self, ctx, v, flows, jac);
    }

    fn lines(&self, ctx: &Ctx, v: &[f64], lines: &mut [Line<f64>; 2]) -> bool {
        let (i, g) = self.coil_branch(ctx, at(v, 0) - at(v, 1));
        *lines = [line(i, g), conductance(v, (2, 3), self.contact_conductance())];
        true
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        let dt = ctx.dt.value();
        let volts = at(v, 0) - at(v, 1);
        let before = self.coil_current.value().abs();
        self.coil_current = Amps::new(self.coil_branch(ctx, volts).0);
        self.contact_current = Amps::new(self.contact_conductance() * (at(v, 2) - at(v, 3)));
        let i = self.coil_current.value().abs();
        let moving = if self.closed { i < self.drop_out } else { i >= self.pull_in };
        let threshold = if self.closed { self.drop_out } else { self.pull_in };
        let settle = (volts / self.coil.value()).abs();
        let past = self.time_past(dt, (before, i, settle), threshold, !self.closed);
        self.timer = if moving { self.timer + past } else { 0.0 };
        let needed = if self.closed { self.release } else { self.operate };
        // A step's end within a microsecond of the time counts as reaching it (rounding of the summed steps).
        if moving && self.timer >= needed - 1e-9 && !self.welded {
            self.closed = !self.closed;
            self.timer = 0.0;
        }
    }
}
