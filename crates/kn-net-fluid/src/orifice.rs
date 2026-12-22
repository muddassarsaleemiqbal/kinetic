//! A sharp-edged orifice: `Q = Cd A √(2 Δp / ρ)` (Merritt, *Hydraulic Control Systems*, section 3.2), with a
//! smooth laminar region near zero so Newton's method is well posed there:
//! `Q = Cd A √(2/ρ) Δp / (Δp² + p_t²)^¼`. It is linear for `|Δp| ≪ p_t` and within 0.25 % of the square-root
//! law above `10 p_t`. Its derivative is positive everywhere.
//!
//! A round hole's transition `p_t` comes from its own size and the fluid's viscosity ([`round_transition`]): below
//! it the flow is laminar, `Q = 2 δ² d A Δp / μ` with `δ = 0.2` (Merritt, section 3.2, after Wuest 1954), and the
//! smooth law above is exactly that line near zero when `p_t` is set where the two laws meet, at a Reynolds number
//! `(Cd/δ)² ≈ 9.3`. For coolant through an 8 mm hole that is a few pascals, so a tank draining by its own head of
//! 1.6 kPa flows by the square-root law (issue #142). Metering lands (spools, poppets, pilot stages) keep the fixed
//! [`VALVE_TRANSITION`]: their opening is a thin annulus whose hydraulic diameter the valve does not carry, and they
//! work at tens of bar, far above it (decisions §458).

use kn_units::{CubicMetersPerSecond, Pascals, SquareMeters};

use super::Fluid;
use kn_net_core::stamp::{at, between};
use kn_net_core::{Ctx, Element, Node};

/// The discharge coefficient of a sharp-edged orifice (Merritt, section 3.2).
pub(crate) const CD: f64 = 0.61;
/// The laminar transition pressure of a metering land, Pa.
pub(crate) const VALVE_TRANSITION: f64 = 2e4;
/// The laminar flow coefficient `δ` of a sharp-edged orifice, `Cd = δ √Re` (Merritt, section 3.2, after Wuest).
const LAMINAR_DELTA: f64 = 0.2;

/// The laminar transition pressure, Pa, of a round hole of `area` (m²) passing `fluid`: where the laminar law
/// `Q = 2 δ² d A Δp / μ` meets the square-root law, `p_t = (ρ/2) (Re_t μ / (Cd ρ d))²`, `Re_t = (Cd/δ)²`. A shut or
/// vanishing hole gives infinity, which [`orifice_flow`] reads as no flow.
pub(crate) fn round_transition(area: f64, fluid: &Fluid) -> f64 {
    let rho = fluid.density.value();
    let d = libm::sqrt(4.0 * kn_math::det::max(area, 0.0) / core::f64::consts::PI);
    let re = (CD / LAMINAR_DELTA) * (CD / LAMINAR_DELTA);
    let v = re * fluid.viscosity.value() / (CD * rho * d);
    0.5 * rho * v * v
}

/// The orifice law: the flow through area `area` (m²) at pressure drop `dp` (Pa), with laminar transition
/// `transition` (Pa), and its derivative. No area, or a transition that is not a positive finite number, passes
/// nothing.
pub(crate) fn orifice_flow(area: f64, dp: f64, density: f64, transition: f64) -> (f64, f64) {
    if !(area > 0.0 && transition > 0.0 && transition.is_finite()) {
        return (0.0, 0.0);
    }
    let k = CD * area * libm::sqrt(2.0 / density);
    // Scaled by the transition so a tiny hole's large one cannot overflow: x = Δp/p_t.
    let x = dp / transition;
    let s = x * x + 1.0;
    let q4 = libm::sqrt(libm::sqrt(s));
    let root = libm::sqrt(transition);
    let q = k * root * x / q4;
    // d/dx [x (x² + 1)^(-1/4)] = (x²/2 + 1) / (x² + 1)^(5/4), and dx/dΔp = 1/p_t.
    let dq = k / root * (0.5 * x * x + 1.0) / (s * q4);
    (q, dq)
}

/// A fixed orifice between two nodes.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Orifice {
    terminals: [Node; 2],
    area: SquareMeters,
    fluid: Fluid,
    /// What the liquid standing over the first terminal's side adds there, Pa.
    head: f64,
    /// The liquid's viscosity over `fluid`'s.
    #[serde(default = "same")]
    thick: f64,
    flow: CubicMetersPerSecond,
}

const fn same() -> f64 {
    1.0
}

impl Orifice {
    /// An orifice of `area` for `fluid`.
    #[must_use]
    pub fn new(a: Node, b: Node, area: SquareMeters, fluid: Fluid) -> Self {
        Self { terminals: [a, b], area, fluid, head: 0.0, thick: 1.0, flow: CubicMetersPerSecond::ZERO }
    }

    /// Sets its area, as a leak opens or grows; zero shuts it.
    pub fn set_area(&mut self, area: SquareMeters) {
        self.area = SquareMeters::new(area.value().max(0.0));
    }

    /// Sets what the liquid standing over it on its first terminal's side adds to the pressure there: a hole low in a
    /// vessel whose node is its top.
    pub const fn set_head(&mut self, head: Pascals) {
        self.head = head.value();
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

    /// Its flow at pressure drop `dp` and the flow's slope.
    fn law(&self, dp: f64) -> (f64, f64) {
        let area = self.area.value();
        let transition = self.thick * self.thick * round_transition(area, &self.fluid);
        orifice_flow(area, dp + self.head, self.fluid.density.value(), transition)
    }
}

impl Element<f64> for Orifice {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn set_viscosity(&mut self, ratio: f64) {
        if ratio.is_finite() && ratio > 0.0 {
            self.thick = ratio;
        }
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (q, g) = self.law(at(v, 0) - at(v, 1));
        between(flows, jac, 2, (0, 1), q, g);
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        let dp = at(v, 0) - at(v, 1);
        self.flow = CubicMetersPerSecond::new(self.law(dp).0);
    }
}
