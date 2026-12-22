//! A laminar leak path: `Q = G Δp`, `G` falling as the oil thickens, `G = G_ref μ_ref / μ` (Hagen–Poiseuille's flow
//! through a narrow gap goes as `h³ / μ`; a journal bearing's side leakage likewise: Hamrock, Schmid & Jacobson,
//! *Fundamentals of Fluid Film Lubrication*, 2nd ed. 2004, ch. 12). An engine's main and big-end bearings, fed from its
//! gallery and draining to its sump, are one such path: what sets the gallery's pressure from the pump's delivery.

use kn_units::CubicMetersPerSecond;

use kn_net_core::stamp::{at, between};
use kn_net_core::{Ctx, Element, Node};

/// A laminar leak between two nodes.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Leak {
    terminals: [Node; 2],
    /// Its conductance with the oil at its reference viscosity, m³/(s·Pa).
    reference: f64,
    /// The oil's viscosity over its reference.
    ratio: f64,
    /// The share of its passages open (a filter's media as it clogs).
    open: f64,
    flow: CubicMetersPerSecond,
}

impl Leak {
    /// A leak passing `rated` at `drop` with the oil at its reference viscosity. A drop or flow that is not finite
    /// and positive leaks nothing.
    #[must_use]
    pub fn new(a: Node, b: Node, rated: CubicMetersPerSecond, drop: kn_units::Pascals) -> Self {
        let g = rated.value() / drop.value();
        let reference = if g.is_finite() && g > 0.0 { g } else { 0.0 };
        Self { terminals: [a, b], reference, ratio: 1.0, open: 1.0, flow: CubicMetersPerSecond::ZERO }
    }

    /// Sets the oil's viscosity over its reference (a cold start's thick oil is several times it); a ratio that is not
    /// finite and positive is ignored.
    pub fn set_viscosity_ratio(&mut self, ratio: f64) {
        if ratio.is_finite() && ratio > 0.0 {
            self.ratio = ratio;
        }
    }

    /// Sets the share of its passages open, 0 to 1: a filter's media clogging (Darcy's law: the flow through a porous
    /// bed goes as its open area at the same drop). Outside 0 to 1 it is held to them.
    pub fn set_open(&mut self, share: f64) {
        if !share.is_nan() {
            self.open = share.clamp(0.0, 1.0);
        }
    }

    /// Its conductance now, m³/(s·Pa).
    #[must_use]
    pub fn conductance(&self) -> f64 {
        self.reference * self.open / self.ratio
    }

    /// The flow from the first terminal to the second at the last commit.
    #[must_use]
    pub fn flow(&self) -> CubicMetersPerSecond {
        self.flow
    }
}

impl Element<f64> for Leak {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn set_viscosity(&mut self, ratio: f64) {
        self.set_viscosity_ratio(ratio);
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let g = self.conductance();
        between(flows, jac, 2, (0, 1), g * (at(v, 0) - at(v, 1)), g);
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        self.flow = CubicMetersPerSecond::new(self.conductance() * (at(v, 0) - at(v, 1)));
    }
}
