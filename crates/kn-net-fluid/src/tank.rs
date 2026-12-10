//! A vented tank: its outlet at the bottom sees the liquid's head, `p = ρ g h`, and the tank's contents rise and
//! fall with the flows through it (continuity). The outlet fitting is a stiff linear conductance.

use kn_units::{CubicMeters, Meters, Pascals, SquareMeters};

use super::Fluid;
use kn_net_core::stamp::{at, shunt};
use kn_net_core::{Ctx, Element, Node};

/// Standard gravity, m/s² (ISO 80000-3).
const G: f64 = 9.806_65;
/// The outlet fitting's conductance, m³/(s·Pa).
const OUTLET: f64 = 1e-7;

/// A vented tank with one outlet.
#[derive(Clone, Debug)]
pub struct Tank {
    terminals: [Node; 1],
    floor: SquareMeters,
    capacity: CubicMeters,
    contents: CubicMeters,
    density: f64,
}

impl Tank {
    /// A tank of `floor` area and `capacity`, holding `contents` of `fluid`.
    #[must_use]
    pub fn new(outlet: Node, floor: SquareMeters, capacity: CubicMeters, contents: CubicMeters, fluid: Fluid) -> Self {
        Self { terminals: [outlet], floor, capacity, contents, density: fluid.density.value() }
    }

    /// The liquid's depth.
    #[must_use]
    pub fn level(&self) -> Meters {
        self.contents / self.floor
    }

    /// The liquid it holds.
    #[must_use]
    pub fn contents(&self) -> CubicMeters {
        self.contents
    }

    /// Its fill, 0 to 1.
    #[must_use]
    pub fn fill(&self) -> f64 {
        self.contents / self.capacity
    }

    /// The head at its outlet.
    #[must_use]
    pub fn head(&self) -> Pascals {
        Pascals::new(self.density * G * self.level().value())
    }

    fn flow(&self, p: f64) -> f64 {
        let q = OUTLET * (p - self.head().value());
        // An empty tank delivers nothing: only inflow is allowed.
        if self.contents.value() <= 0.0 { kn_math::det::max(q, 0.0) } else { q }
    }
}

impl Element<f64> for Tank {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let q = self.flow(at(v, 0));
        let g = if self.contents.value() <= 0.0 && q <= 0.0 { 0.0 } else { OUTLET };
        shunt(flows, jac, 1, 0, q, g);
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        let q = self.flow(at(v, 0));
        self.contents = (self.contents + CubicMeters::new(q * ctx.dt.value())).clamp(CubicMeters::ZERO, self.capacity);
    }
}
