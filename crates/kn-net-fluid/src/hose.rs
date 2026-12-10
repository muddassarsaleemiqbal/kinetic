//! A hose or pipe: laminar friction (Hagen-Poiseuille) plus turbulent friction (Darcy-Weisbach), solved for the
//! flow: `Δp = R Q + K Q |Q|` with `R = 128 μ L / (π d⁴)` and `K = f (L/d) ρ / (2 A²)` (White, *Fluid Mechanics*,
//! 7th ed., sections 6.4 and 6.6), here with `f = 0.03`, the Moody chart's value for smooth hose at the
//! Reynolds numbers of working flows. Inverted: `Q = sign(Δp) (√(R² + 4 K |Δp|) − R) / (2 K)`, smooth through
//! zero. Its fluid's speed `Q / A` is what the flow view draws.

use kn_units::{CubicMetersPerSecond, Meters, MetersPerSecond, Pascals};

use super::Fluid;
use kn_net_core::stamp::{at, between};
use kn_net_core::{Ctx, Element, Node};

/// The turbulent friction factor used (Moody chart, smooth hose).
const FRICTION: f64 = 0.03;

/// A hose or pipe.
#[derive(Clone, Debug)]
pub struct Hose {
    terminals: [Node; 2],
    bore: Meters,
    length: Meters,
    laminar: f64,
    turbulent: f64,
    flow: CubicMetersPerSecond,
    pressure: Pascals,
}

impl Hose {
    /// A hose of inside diameter `bore` and `length` carrying `fluid`.
    #[must_use]
    pub fn new(a: Node, b: Node, bore: Meters, length: Meters, fluid: Fluid) -> Self {
        let (d, l) = (bore.value(), length.value());
        let area = core::f64::consts::PI * d * d / 4.0;
        let laminar = 128.0 * fluid.viscosity.value() * l / (core::f64::consts::PI * d * d * d * d);
        let turbulent = FRICTION * l / d * fluid.density.value() / (2.0 * area * area);
        Self {
            terminals: [a, b],
            bore,
            length,
            laminar,
            turbulent,
            flow: CubicMetersPerSecond::ZERO,
            pressure: Pascals::ZERO,
        }
    }

    fn law(&self, dp: f64) -> (f64, f64) {
        let (r, k) = (self.laminar, self.turbulent);
        let root = libm::sqrt(r * r + 4.0 * k * dp.abs());
        let q = dp.signum() * (root - r) / (2.0 * k);
        (q, 1.0 / root)
    }

    /// The flow from its first end to its second.
    #[must_use]
    pub fn flow(&self) -> CubicMetersPerSecond {
        self.flow
    }

    /// The fluid's mean speed along it, first end to second.
    #[must_use]
    pub fn velocity(&self) -> MetersPerSecond {
        let d = self.bore.value();
        MetersPerSecond::new(self.flow.value() / (core::f64::consts::PI * d * d / 4.0))
    }

    /// The mean of its two ends' pressures.
    #[must_use]
    pub fn pressure(&self) -> Pascals {
        self.pressure
    }

    /// Its length.
    #[must_use]
    pub fn length(&self) -> Meters {
        self.length
    }

    /// Its bore.
    #[must_use]
    pub fn bore(&self) -> Meters {
        self.bore
    }
}

impl Element<f64> for Hose {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (q, g) = self.law(at(v, 0) - at(v, 1));
        between(flows, jac, 2, (0, 1), q, g);
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        self.flow = CubicMetersPerSecond::new(self.law(at(v, 0) - at(v, 1)).0);
        self.pressure = Pascals::new(0.5 * (at(v, 0) + at(v, 1)));
    }
}
