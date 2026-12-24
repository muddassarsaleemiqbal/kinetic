//! A resistor and a switch.

use kn_units::{Amps, Ohms, Volts};

use kn_net_core::stamp::{at, conductance, whole};
use kn_net_core::{Branch, Ctx, Element, Line, Node};

/// A fixed resistance (Ohm's law).
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Resistor {
    terminals: [Node; 2],
    resistance: Ohms,
    current: Amps,
    voltage: Volts,
}

impl Resistor {
    /// A resistance between two nodes.
    #[must_use]
    pub fn new(a: Node, b: Node, resistance: Ohms) -> Self {
        Self { terminals: [a, b], resistance, current: Amps::ZERO, voltage: Volts::ZERO }
    }

    /// The current from the first terminal to the second, at the last commit.
    #[must_use]
    pub fn current(&self) -> Amps {
        self.current
    }

    /// The voltage across it, first terminal minus second.
    #[must_use]
    pub fn voltage(&self) -> Volts {
        self.voltage
    }

    /// Its resistance.
    #[must_use]
    pub fn resistance(&self) -> Ohms {
        self.resistance
    }

    /// Changes its resistance in place, its terminals kept, so the network's topology stands: an ageing insulation's
    /// leakage or a corroding joint's rise. Not a number, or not positive, is ignored.
    pub fn set_resistance(&mut self, resistance: Ohms) {
        if resistance.value().is_finite() && resistance.value() > 0.0 {
            self.resistance = resistance;
        }
    }
}

impl Element<f64> for Resistor {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn branches(&self) -> &[Branch] {
        &[Branch::Pair(0, 1)]
    }

    fn eval(&self, ctx: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        whole(self, ctx, v, flows, jac);
    }

    fn lines(&self, _: &Ctx, v: &[f64], lines: &mut [Line<f64>; 2]) -> bool {
        lines[0] = conductance(v, (0, 1), 1.0 / self.resistance.value());
        true
    }

    // Its commit is a function of its potentials alone (exact latency).
    fn steady(&self) -> bool {
        true
    }
    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        self.voltage = Volts::new(at(v, 0) - at(v, 1));
        self.current = self.voltage / self.resistance;
    }
}

/// A switch: its contact resistance when closed, open circuit when open.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Switch {
    terminals: [Node; 2],
    /// Whether it is closed.
    pub closed: bool,
    contact: Ohms,
    current: Amps,
}

impl Switch {
    /// A switch, open, with a 1 mΩ contact (a typical toggle or relay contact).
    #[must_use]
    pub fn new(a: Node, b: Node) -> Self {
        Self { terminals: [a, b], closed: false, contact: Ohms::new(1e-3), current: Amps::ZERO }
    }

    /// The current through it at the last commit.
    #[must_use]
    pub fn current(&self) -> Amps {
        self.current
    }
}

impl Element<f64> for Switch {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn branches(&self) -> &[Branch] {
        &[Branch::Pair(0, 1)]
    }

    fn eval(&self, ctx: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        whole(self, ctx, v, flows, jac);
    }

    fn lines(&self, _: &Ctx, v: &[f64], lines: &mut [Line<f64>; 2]) -> bool {
        lines[0] = conductance(v, (0, 1), if self.closed { 1.0 / self.contact.value() } else { 0.0 });
        true
    }

    // Its commit is a function of its potentials alone (exact latency).
    fn steady(&self) -> bool {
        true
    }
    // Exact latency: its stamp reads whether it is closed; its contact is fixed.
    fn stamp_key(&self) -> Option<u64> {
        Some(u64::from(self.closed))
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        if !self.closed {
            self.current = Amps::ZERO;
            return;
        }
        let g = 1.0 / self.contact.value();
        self.current = Amps::new(g * (at(v, 0) - at(v, 1)));
    }
}
