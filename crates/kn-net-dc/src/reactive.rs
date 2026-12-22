//! A capacitor and an inductor, each its stored quantity's rate by backward Euler: `i = C dv/dt` and `v = L di/dt`, a
//! conductance beside the last step's stored value (the companion models of Ho, Ruehli & Brennan, 1975). Backward Euler
//! rather than SPICE's trapezoidal rule, which rings from step to step after a switching (Nagel, *SPICE2*, UCB/ERL
//! M520, 1975, section 4.3): it only ever loses energy, and a time constant far under the step settles at once.

use kn_units::{Amps, Farads, Henries, Joules, Volts};

use kn_net_core::stamp::{at, between};
use kn_net_core::{Branch, Ctx, Element, Node};

/// A capacitor.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Capacitor {
    terminals: [Node; 2],
    capacitance: Farads,
    voltage: Volts,
    current: Amps,
}

impl Capacitor {
    /// A capacitance between two nodes, discharged.
    #[must_use]
    pub fn new(a: Node, b: Node, capacitance: Farads) -> Self {
        Self { terminals: [a, b], capacitance, voltage: Volts::ZERO, current: Amps::ZERO }
    }

    /// The same, charged to `voltage`, first terminal over second.
    #[must_use]
    pub fn charged(self, voltage: Volts) -> Self {
        Self { voltage, ..self }
    }

    /// Its voltage, first terminal minus second, at the last commit.
    #[must_use]
    pub fn voltage(&self) -> Volts {
        self.voltage
    }

    /// The current from its first terminal to its second over the last step.
    #[must_use]
    pub fn current(&self) -> Amps {
        self.current
    }

    /// The energy it holds, `C v² / 2`.
    #[must_use]
    pub fn energy(&self) -> Joules {
        let v = self.voltage.value();
        Joules::new(0.5 * self.capacitance.value() * v * v)
    }

    fn branch(&self, ctx: &Ctx, volts: f64) -> (f64, f64) {
        let g = self.capacitance.value() / ctx.dt.value();
        (g * (volts - self.voltage.value()), g)
    }
}

impl Element<f64> for Capacitor {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn branches(&self) -> &[Branch] {
        &[Branch::Pair(0, 1)]
    }

    fn eval(&self, ctx: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (i, g) = self.branch(ctx, at(v, 0) - at(v, 1));
        between(flows, jac, 2, (0, 1), i, g);
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        let volts = at(v, 0) - at(v, 1);
        self.current = Amps::new(self.branch(ctx, volts).0);
        self.voltage = Volts::new(volts);
    }
}

/// An inductor.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Inductor {
    terminals: [Node; 2],
    inductance: Henries,
    current: Amps,
}

impl Inductor {
    /// An inductance between two nodes, carrying nothing.
    #[must_use]
    pub fn new(a: Node, b: Node, inductance: Henries) -> Self {
        Self { terminals: [a, b], inductance, current: Amps::ZERO }
    }

    /// The current from its first terminal to its second at the last commit.
    #[must_use]
    pub fn current(&self) -> Amps {
        self.current
    }

    /// The energy it holds, `L i² / 2`.
    #[must_use]
    pub fn energy(&self) -> Joules {
        let i = self.current.value();
        Joules::new(0.5 * self.inductance.value() * i * i)
    }

    fn branch(&self, ctx: &Ctx, volts: f64) -> (f64, f64) {
        let g = ctx.dt.value() / self.inductance.value();
        (self.current.value() + g * volts, g)
    }
}

impl Element<f64> for Inductor {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn branches(&self) -> &[Branch] {
        &[Branch::Pair(0, 1)]
    }

    fn eval(&self, ctx: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (i, g) = self.branch(ctx, at(v, 0) - at(v, 1));
        between(flows, jac, 2, (0, 1), i, g);
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        self.current = Amps::new(self.branch(ctx, at(v, 0) - at(v, 1)).0);
    }
}
