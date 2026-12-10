//! An electromechanical relay: a coil (its resistance and inductance, `V = R i + L di/dt`, integrated by backward
//! Euler) whose current pulls in an armature that closes a contact. It pulls in once the coil has carried at least
//! its pull-in current for its operate time, and drops out once it has carried less than its drop-out current for
//! its release time (IEC 61810-1, clause 3: operate and release values and times). The contact's state moves at
//! the step's end, so it acts from the next step, as the armature's travel takes time.

use kn_units::{Amps, Henries, Ohms, Seconds, Volts};

use kn_net_core::stamp::{at, between};
use kn_net_core::{Ctx, Element, Node};

/// A relay. Terminals: coil +, coil −, contact a, contact b (normally open).
#[derive(Clone, Debug)]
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
            timer: 0.0,
            coil_current: Amps::ZERO,
            contact_current: Amps::ZERO,
        }
    }

    fn coil_branch(&self, ctx: &Ctx, volts: f64) -> (f64, f64) {
        let l_dt = self.inductance.value() / ctx.dt.value();
        let g = 1.0 / (self.coil.value() + l_dt);
        (g * (volts + l_dt * self.coil_current.value()), g)
    }

    fn contact_conductance(&self) -> f64 {
        if self.closed { 1.0 / self.contact.value() } else { 0.0 }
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

    fn eval(&self, ctx: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (i, g) = self.coil_branch(ctx, at(v, 0) - at(v, 1));
        between(flows, jac, 4, (0, 1), i, g);
        let gc = self.contact_conductance();
        between(flows, jac, 4, (2, 3), gc * (at(v, 2) - at(v, 3)), gc);
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        let dt = ctx.dt.value();
        self.coil_current = Amps::new(self.coil_branch(ctx, at(v, 0) - at(v, 1)).0);
        self.contact_current = Amps::new(self.contact_conductance() * (at(v, 2) - at(v, 3)));
        let i = self.coil_current.value().abs();
        let moving = if self.closed { i < self.drop_out } else { i >= self.pull_in };
        self.timer = if moving { self.timer + dt } else { 0.0 };
        let needed = if self.closed { self.release } else { self.operate };
        // A step's end within a microsecond of the time counts as reaching it (rounding of the summed steps).
        if moving && self.timer >= needed - 1e-9 {
            self.closed = !self.closed;
            self.timer = 0.0;
        }
    }
}
