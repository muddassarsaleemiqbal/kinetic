//! A quick coupling (ISO 7241 series A, ISO 16028 flat-faced): two halves, each with a poppet that shuts its own hose until the other half
//! pushes it in. A hand has to push both poppets in against whatever pressure their hoses hold, so a hose shut off with its load still on
//! it, or one that has lain in the sun, cannot be coupled until it is let down.

use kn_net_core::stamp::{at, between};
use kn_net_core::{Ctx, Element, Node};
use kn_units::{CubicMeters, CubicMetersPerSecond, Newtons, Pascals, SquareMeters};

use crate::Fluid;
use crate::orifice::{VALVE_TRANSITION, orifice_flow};

/// The force of the two poppets' springs and the sleeve's, N.
const SPRINGS: f64 = 80.0;

/// A quick coupling between two hoses. Terminals: the two halves.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct QuickCoupling {
    terminals: [Node; 2],
    /// The way through it, joined.
    way: SquareMeters,
    /// Each poppet's face.
    face: SquareMeters,
    fluid: Fluid,
    joined: bool,
    held: [f64; 2],
    flow: f64,
}

impl QuickCoupling {
    /// One with a way of `way` through it and poppets of `face`, joined.
    #[must_use]
    pub const fn new(terminals: [Node; 2], way: SquareMeters, face: SquareMeters, fluid: Fluid) -> Self {
        Self { terminals, way, face, fluid, joined: true, held: [0.0; 2], flow: 0.0 }
    }

    /// The push it takes to join its halves now.
    #[must_use]
    pub fn takes(&self) -> Newtons {
        let [a, b] = self.held.map(|p| kn_math::det::max(p, 0.0));
        Newtons::new(SPRINGS + (a + b) * self.face.value())
    }

    /// Pushes its halves together with `push`; `false` where that is not enough.
    pub fn join(&mut self, push: Newtons) -> bool {
        self.joined |= push.value() >= self.takes().value();
        self.joined
    }

    /// Pulls its sleeve back: both halves shut, and a little oil is spilt, what stood between their faces.
    pub fn part(&mut self) -> CubicMeters {
        let spilt = if self.joined { self.face.value() * 2e-3 } else { 0.0 };
        self.joined = false;
        CubicMeters::new(spilt)
    }

    /// Whether its halves are joined.
    #[must_use]
    pub const fn joined(&self) -> bool {
        self.joined
    }

    /// The pressures its two hoses hold at the last commit.
    #[must_use]
    pub fn held(&self) -> [Pascals; 2] {
        self.held.map(Pascals::new)
    }

    /// The flow from its first half to its second at the last commit.
    #[must_use]
    pub const fn flow(&self) -> CubicMetersPerSecond {
        CubicMetersPerSecond::new(self.flow)
    }

    fn law(&self, v: &[f64]) -> (f64, f64) {
        let area = if self.joined { self.way.value() } else { 0.0 };
        orifice_flow(area, at(v, 0) - at(v, 1), self.fluid.density.value(), VALVE_TRANSITION)
    }
}

impl Element<f64> for QuickCoupling {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (q, g) = self.law(v);
        between(flows, jac, 2, (0, 1), q, g);
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        self.flow = self.law(v).0;
        self.held = [at(v, 0), at(v, 1)];
    }
}
