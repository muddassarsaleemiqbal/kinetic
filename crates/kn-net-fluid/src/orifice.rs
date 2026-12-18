//! A sharp-edged orifice: `Q = Cd A √(2 Δp / ρ)` (Merritt, *Hydraulic Control Systems*, section 3.2), with a
//! smooth laminar region near zero so Newton's method is well posed there:
//! `Q = Cd A √(2/ρ) Δp / (Δp² + p_t²)^¼`. It is linear for `|Δp| ≪ p_t` and within 0.25 % of the square-root
//! law above `10 p_t`. Its derivative is positive everywhere.

use kn_units::{CubicMetersPerSecond, SquareMeters};

use super::Fluid;
use kn_net_core::stamp::{at, between};
use kn_net_core::{Ctx, Element, Node};

/// The discharge coefficient of a sharp-edged orifice (Merritt, section 3.2).
pub(crate) const CD: f64 = 0.61;
/// The laminar transition pressure, Pa.
pub(crate) const TRANSITION: f64 = 2e4;

/// The orifice law: the flow through area `area` (m²) at pressure drop `dp` (Pa) and its derivative.
pub(crate) fn orifice_flow(area: f64, dp: f64, density: f64) -> (f64, f64) {
    let k = CD * area * libm::sqrt(2.0 / density);
    let s = dp * dp + TRANSITION * TRANSITION;
    let q4 = libm::sqrt(libm::sqrt(s));
    let q = k * dp / q4;
    // d/dx [x (x² + a²)^(-1/4)] = (x²/2 + a²) / (x² + a²)^(5/4)
    let dq = k * (0.5 * dp * dp + TRANSITION * TRANSITION) / (s * q4);
    (q, dq)
}

/// A fixed orifice between two nodes.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Orifice {
    terminals: [Node; 2],
    area: SquareMeters,
    fluid: Fluid,
    flow: CubicMetersPerSecond,
}

impl Orifice {
    /// An orifice of `area` for `fluid`.
    #[must_use]
    pub fn new(a: Node, b: Node, area: SquareMeters, fluid: Fluid) -> Self {
        Self { terminals: [a, b], area, fluid, flow: CubicMetersPerSecond::ZERO }
    }

    /// Sets its area, as a leak opens or grows; zero shuts it.
    pub fn set_area(&mut self, area: SquareMeters) {
        self.area = SquareMeters::new(area.value().max(0.0));
    }

    /// Its area.
    #[must_use]
    pub fn area(&self) -> SquareMeters {
        self.area
    }

    /// The flow from the first terminal to the second.
    #[must_use]
    pub fn flow(&self) -> CubicMetersPerSecond {
        self.flow
    }
}

impl Element<f64> for Orifice {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (q, g) = orifice_flow(self.area.value(), at(v, 0) - at(v, 1), self.fluid.density.value());
        between(flows, jac, 2, (0, 1), q, g);
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        let dp = at(v, 0) - at(v, 1);
        self.flow = CubicMetersPerSecond::new(orifice_flow(self.area.value(), dp, self.fluid.density.value()).0);
    }
}
