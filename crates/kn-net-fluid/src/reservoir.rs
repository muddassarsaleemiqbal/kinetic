//! A tank whose pressure is set from outside, by the air shut in over its liquid: it holds its node at that pressure
//! through a stiff fitting, as [`crate::Tank`]'s outlet does at its head.

use kn_units::Pascals;

use kn_net_core::stamp::{at, shunt};
use kn_net_core::{Ctx, Element, Node};

/// The fitting's conductance, m³/(s·Pa) ([`crate::Tank`]'s).
const FITTING: f64 = 1e-7;

/// The tank, at its node.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Reservoir {
    terminals: [Node; 1],
    pressure: f64,
}

impl Reservoir {
    /// One open to the air, at `node`.
    #[must_use]
    pub const fn new(node: Node) -> Self {
        Self { terminals: [node], pressure: 0.0 }
    }

    /// Sets the pressure over its liquid, gauge.
    pub const fn set_pressure(&mut self, gauge: Pascals) {
        self.pressure = gauge.value();
    }
}

impl Element<f64> for Reservoir {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        shunt(flows, jac, 1, 0, FITTING * (at(v, 0) - self.pressure), FITTING);
    }

    fn commit(&mut self, _: &Ctx, _: &[f64]) {}
}
