//! A pressure-atomising burner: fuel sprays through its nozzle (an orifice to the chamber, at atmospheric
//! pressure) and burns, giving heat `ρ Q LHV η`. Its nozzle is rated the burner trade's way, US gallons per hour
//! at 100 psi (EN 293 nozzles); a 1.0 gph nozzle passes about 3.79 L/h (64 kW of diesel) at 6.9 bar.

use kn_units::{CubicMetersPerSecond, SquareMeters, Watts};

use super::Fluid;
use super::orifice::{CD, orifice_flow, round_transition};
use kn_net_core::stamp::{at, shunt};
use kn_net_core::{Ctx, Element, Node};

/// Combustion efficiency of a tuned pressure-jet burner (EN 267 asks for at least 0.92 at full fire).
const EFFICIENCY: f64 = 0.92;

/// A burner on a fuel node.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Burner {
    terminals: [Node; 1],
    area: SquareMeters,
    fluid: Fluid,
    flow: CubicMetersPerSecond,
}

impl Burner {
    /// A burner with a nozzle of `gph` US gallons per hour at 100 psi.
    #[must_use]
    pub fn nozzle(fuel: Node, gph: f64, fluid: Fluid) -> Self {
        let q = gph * 3.785_41e-3 / 3600.0;
        let dp = 689_476.0;
        let area = q / (CD * libm::sqrt(2.0 * dp / fluid.density.value()));
        Self { terminals: [fuel], area: SquareMeters::new(area), fluid, flow: CubicMetersPerSecond::ZERO }
    }

    /// The fuel it burns.
    #[must_use]
    pub fn flow(&self) -> CubicMetersPerSecond {
        self.flow
    }

    /// Its nozzle's flow at pressure `p` over the chamber and the flow's slope.
    fn law(&self, p: f64) -> (f64, f64) {
        let area = self.area.value();
        orifice_flow(area, p, self.fluid.density.value(), round_transition(area, &self.fluid))
    }

    /// The heat it gives.
    #[must_use]
    pub fn heat(&self) -> Watts {
        let q = kn_math::det::max(self.flow.value(), 0.0);
        Watts::new(q * self.fluid.density.value() * self.fluid.heating_value.value() * EFFICIENCY)
    }
}

impl Element<f64> for Burner {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (q, g) = self.law(at(v, 0));
        shunt(flows, jac, 1, 0, q, g);
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        self.flow = CubicMetersPerSecond::new(self.law(at(v, 0)).0);
    }
}
