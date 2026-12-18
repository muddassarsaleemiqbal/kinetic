//! A steady mass flow into a node: a compressor's free air delivery, `ṁ = ρ_a Q_FAD` with `ρ_a` the intake air's
//! density (ISO 1217:2009, annex C: free air delivery is the volume flow at the intake's conditions).

use kn_net_core::stamp::shunt;
use kn_net_core::{Ctx, Element, Node};
use kn_units::{CubicMetersPerSecond, Kelvin, KilogramsPerSecond, Pascals};

use super::air::Gas;

/// A steady delivery of gas into a node, whatever its pressure.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Supply {
    terminals: [Node; 1],
    flow: f64,
}

impl Supply {
    /// `flow` delivered into `node`.
    #[must_use]
    pub fn new(node: Node, flow: KilogramsPerSecond) -> Self {
        Self { terminals: [node], flow: flow.value() }
    }

    /// A compressor's free air delivery `delivery`, drawn in at `pressure` (absolute) and `temperature`.
    #[must_use]
    pub fn free_air(
        node: Node,
        delivery: CubicMetersPerSecond,
        gas: Gas,
        (pressure, temperature): (Pascals, Kelvin),
    ) -> Self {
        let density = pressure.value() / (gas.constant.value() * temperature.value());
        Self::new(node, KilogramsPerSecond::new(density * delivery.value()))
    }

    /// Its delivery.
    #[must_use]
    pub fn flow(&self) -> KilogramsPerSecond {
        KilogramsPerSecond::new(self.flow)
    }
}

impl Element<f64> for Supply {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn eval(&self, _: &Ctx, _: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        shunt(flows, jac, 1, 0, -self.flow, 0.0);
    }
}
