//! Insulation that leaks: a conductance from a live part to earth, nothing while it is sound, set as water gets into a box
//! ([`kn_net_protection::Enclosure`]) or as it ages. A residual-current device upstream sees what it passes.

use kn_math::Complex;
use kn_net_core::stamp::{at, between};
use kn_net_core::{Ctx, Element, Node};
use kn_units::{Amps, Siemens};

/// A leak. Terminals: the live part, and earth.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Leak {
    terminals: [Node; 2],
    conductance: Siemens,
    current: Complex,
}

impl Leak {
    /// Sound insulation between `live` and `earth`.
    #[must_use]
    pub const fn new(live: Node, earth: Node) -> Self {
        Self { terminals: [live, earth], conductance: Siemens::new(0.0), current: Complex::ZERO }
    }

    /// Lets it pass `conductance`, its terminals kept, so the network's shape stands. Below nothing, or not a number, is
    /// nothing.
    pub fn set(&mut self, conductance: Siemens) {
        let g = conductance.value();
        self.conductance = Siemens::new(if g.is_finite() { g.max(0.0) } else { 0.0 });
    }

    /// What it passes a volt.
    #[must_use]
    pub const fn conductance(&self) -> Siemens {
        self.conductance
    }

    /// The current through it at the last step (RMS).
    #[must_use]
    pub fn current(&self) -> Amps {
        Amps::new(self.current.abs())
    }
}

impl Element<Complex> for Leak {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn eval(&self, _: &Ctx, v: &[Complex], flows: &mut [Complex], jac: &mut [Complex]) {
        let y = Complex::real(self.conductance.value());
        between(flows, jac, 2, (0, 1), (at(v, 0) - at(v, 1)) * y, y);
    }

    fn commit(&mut self, _: &Ctx, v: &[Complex]) {
        self.current = (at(v, 0) - at(v, 1)) * Complex::real(self.conductance.value());
    }
}
