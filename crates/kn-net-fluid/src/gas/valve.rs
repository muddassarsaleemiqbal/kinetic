//! A pneumatic valve or orifice as ISO 6358-1:2013 (§5.2) rates it, by its sonic conductance `C` and critical
//! pressure ratio `b` (the law in `orifice.rs`), opened to a share of its conductance. Flow reverses with the pressures.

use kn_net_core::stamp::{add, at};
use kn_net_core::{Ctx, Element, Node};
use kn_units::{CubicMetersPerSecondPascal, Kelvin, KilogramsPerSecond};

use super::orifice::Orifice;

/// A valve between two nodes.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Valve {
    terminals: [Node; 2],
    orifice: Orifice,
    /// The share of its conductance open, 0 to 1.
    opening: f64,
    flow: f64,
}

impl Valve {
    /// A valve of sonic conductance `conductance` and critical pressure ratio `critical` between `a` and `b`, open, the
    /// gas reaching it at ISO 8778's reference temperature.
    #[must_use]
    pub fn new(a: Node, b: Node, conductance: CubicMetersPerSecondPascal, critical: f64) -> Self {
        Self { terminals: [a, b], orifice: Orifice::new(conductance, critical), opening: 1.0, flow: 0.0 }
    }

    /// Opens it to `share` of its conductance (0 shut, 1 fully open).
    pub fn set_opening(&mut self, share: f64) {
        self.opening = share.clamp(0.0, 1.0);
    }

    /// The temperature of the gas reaching it, upstream (the network carries no temperature).
    pub fn set_temperature(&mut self, upstream: Kelvin) {
        self.orifice.set_temperature(upstream);
    }

    /// The mass flow from its first terminal to its second at the last commit.
    #[must_use]
    pub fn flow(&self) -> KilogramsPerSecond {
        KilogramsPerSecond::new(self.flow)
    }

    fn law(&self, a: f64, b: f64) -> (f64, f64, f64) {
        let (q, da, db) = self.orifice.law(a, b);
        (self.opening * q, self.opening * da, self.opening * db)
    }
}

impl Element<f64> for Valve {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (q, da, db) = self.law(at(v, 0), at(v, 1));
        add(flows, 0, q);
        add(flows, 1, -q);
        add(jac, 0, da);
        add(jac, 1, db);
        add(jac, 2, -da);
        add(jac, 3, -db);
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        self.flow = self.law(at(v, 0), at(v, 1)).0;
    }
}
