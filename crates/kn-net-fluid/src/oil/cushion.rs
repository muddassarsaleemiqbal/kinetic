//! A cylinder's end cushion: in the last of its stroke a spear on the piston closes the chamber's port, and the oil still in there has to
//! leave through a throttle, so the piston is braked by its own oil instead of its end cap (ISO 10099 tests them so; Merritt, *Hydraulic
//! Control Systems*, 1967, section 3.2 for the throttle). A check valve lets oil in past the spear, or the cylinder would start as slowly
//! as it stops.

use kn_net_core::stamp::{at, between};
use kn_net_core::{Ctx, Element, Node};
use kn_units::{CubicMetersPerSecond, Meters, SquareMeters};

use super::splits::unit;
use crate::Fluid;
use crate::orifice::{VALVE_TRANSITION, orifice_flow};

/// An end cushion. Terminals: the cylinder's chamber, and the port its line is on.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Cushion {
    terminals: [Node; 2],
    port: SquareMeters,
    throttle: SquareMeters,
    spear: Meters,
    fluid: Fluid,
    /// How far the piston is from its end.
    left: f64,
    flow: f64,
}

impl Cushion {
    /// One on `chamber`'s `port`, open to `area` until the spear, `spear` long, goes in, and through `throttle` once it is all the way.
    #[must_use]
    pub fn new(
        [chamber, port]: [Node; 2],
        area: SquareMeters,
        (throttle, spear): (SquareMeters, Meters),
        fluid: Fluid,
    ) -> Self {
        Self { terminals: [chamber, port], port: area, throttle, spear, fluid, left: f64::MAX, flow: 0.0 }
    }

    /// Tells it how far the piston is from the end it cushions, before a step.
    pub const fn set_left(&mut self, left: Meters) {
        self.left = left.value();
    }

    /// Whether the spear is in.
    #[must_use]
    pub fn working(&self) -> bool {
        self.left < self.spear.value()
    }

    /// What oil leaves the chamber through: the spear is tapered, so its gap closes over its length.
    fn way_out(&self) -> f64 {
        let (open, _) = unit(self.left / kn_math::det::max(self.spear.value(), 1e-6));
        let (port, throttle) = (self.port.value(), self.throttle.value());
        throttle + (port - throttle) * open * open
    }

    fn law(&self, v: &[f64]) -> (f64, f64) {
        let drop = at(v, 0) - at(v, 1);
        let area = if drop > 0.0 { self.way_out() } else { self.port.value() };
        orifice_flow(area, drop, self.fluid.density.value(), VALVE_TRANSITION)
    }

    /// The flow out of the chamber at the last commit.
    #[must_use]
    pub const fn flow(&self) -> CubicMetersPerSecond {
        CubicMetersPerSecond::new(self.flow)
    }
}

impl Element<f64> for Cushion {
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
    }
}
