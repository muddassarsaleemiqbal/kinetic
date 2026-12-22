//! Load holding: a pilot-operated check and a hose-burst valve, both screwed into the port of the cylinder they hold (Merritt,
//! *Hydraulic Control Systems*, 1967, section 5.7; HAWE, *Releasable check valves type RHC* and *Hose burst valves type LB*).
//!
//! - **A pilot-operated check** ([`PilotCheck`]) passes oil in and lets none out until its pilot piston, `ratio` times its poppet's
//!   size, pushes the poppet off its seat against the load: `ratio (p_X − p_V) > p_L − p_V`. It then stands open whatever the load, so
//!   the load drops as fast as the oil can go: it is for a stabiliser's leg, not for lowering. When the load runs away the line that
//!   pilots it loses its pressure, the poppet shuts, the pressure comes back and it opens again: the chatter that such a valve makes under
//!   an overrunning load is this one's too.
//! - **A burst valve** ([`BurstValve`]) stands open, a plate held off its seat by a spring. Oil leaving the cylinder drops some bar
//!   across it; at the flow where that drop passes the spring the plate shuts, and stays shut while the load is behind it. It opens again
//!   when the line is brought back to the load's pressure.
//!
//! Both poppets move at a finite rate, from where they were at the last commit: 25 to 50 ms end to end, a burst valve's plate sooner the
//! harder the oil pushes it.

use kn_net_core::stamp::{at, between};
use kn_net_core::{Ctx, Element, Node};
use kn_units::{CubicMetersPerSecond, Pascals, SquareMeters};

use super::splits::{drop, travel};
use crate::Fluid;
use crate::orifice::{CD, VALVE_TRANSITION, orifice_flow};

/// A pilot-operated check's stroke and a burst valve's, s.
const STROKES: [f64; 2] = [0.025, 0.05];
/// The check's spring, Pa.
const SPRING: f64 = 0.5e5;
/// A seated poppet's leakage conductance, m³/(s·Pa): a drop or two a minute at 100 bar.
const SEAT: f64 = 1e-16;

/// The flow through a check of `area` from drop `dp` in its free way past its spring, and its slope.
fn inward(area: f64, dp: f64, fluid: &Fluid) -> (f64, f64) {
    let over = dp - SPRING;
    if over <= 0.0 { (0.0, 0.0) } else { orifice_flow(area, over, fluid.density.value(), VALVE_TRANSITION) }
}

/// A pilot-operated check valve. Terminals: V (the valve's side), L (the load), X (the pilot, which passes no flow).
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct PilotCheck {
    terminals: [Node; 3],
    ratio: f64,
    area: SquareMeters,
    fluid: Fluid,
    open: f64,
    flow: f64,
}

impl PilotCheck {
    /// One from `valve` to `load`, its pilot piston at `pilot` and `ratio` times its poppet's area; `area` fully open.
    #[must_use]
    pub fn new([valve, load, pilot]: [Node; 3], ratio: f64, area: SquareMeters, fluid: Fluid) -> Self {
        Self { terminals: [valve, load, pilot], ratio, area, fluid, open: 0.0, flow: 0.0 }
    }

    /// How far its pilot holds it open, 0 to 1.
    #[must_use]
    pub const fn open(&self) -> f64 {
        self.open
    }

    /// The flow into the load at the last commit, negative when it comes out.
    #[must_use]
    pub const fn flow(&self) -> CubicMetersPerSecond {
        CubicMetersPerSecond::new(self.flow)
    }

    /// The flow from V to L and its slope in their drop.
    fn law(&self, v: &[f64]) -> (f64, f64) {
        let dp = drop(v, 0, 1);
        let area = self.area.value();
        let (held, g) = orifice_flow(area * self.open, dp, self.fluid.density.value(), VALVE_TRANSITION);
        let (checked, h) = inward(area * (1.0 - self.open), dp, &self.fluid);
        (held + checked + SEAT * dp, g + h + SEAT)
    }
}

impl Element<f64> for PilotCheck {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (q, g) = self.law(v);
        between(flows, jac, 3, (0, 1), q, g);
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        self.flow = self.law(v).0;
        let push = self.ratio * drop(v, 2, 0) - drop(v, 1, 0) - SPRING;
        self.open = travel(self.open, if push > 0.0 { 1.0 } else { 0.0 }, ctx.dt.value(), STROKES[0]);
    }
}

/// A hose-burst valve. Terminals: L (the load), V (the hose).
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct BurstValve {
    terminals: [Node; 2],
    /// The drop its plate shuts at, Pa.
    spring: f64,
    area: SquareMeters,
    fluid: Fluid,
    open: f64,
    flow: f64,
}

impl BurstValve {
    /// One from `load` to `hose` that shuts when more than `trip` leaves the load, its plate's spring overcome at a drop of `spring`.
    #[must_use]
    pub fn new([load, hose]: [Node; 2], trip: CubicMetersPerSecond, spring: Pascals, fluid: Fluid) -> Self {
        let speed = kn_math::det::sqrt(2.0 * kn_math::det::max(spring.value(), 1.0) / fluid.density.value());
        let area = SquareMeters::new(trip.value() / (CD * speed));
        Self { terminals: [load, hose], spring: spring.value(), area, fluid, open: 1.0, flow: 0.0 }
    }

    /// How far open its plate stands, 0 to 1.
    #[must_use]
    pub const fn open(&self) -> f64 {
        self.open
    }

    /// The flow out of the load at the last commit, negative when it goes in.
    #[must_use]
    pub const fn flow(&self) -> CubicMetersPerSecond {
        CubicMetersPerSecond::new(self.flow)
    }

    /// The flow from L to V and its slope in their drop: oil going in pushes the plate off its seat.
    fn law(&self, v: &[f64]) -> (f64, f64) {
        let dp = drop(v, 0, 1);
        let area = self.area.value();
        let (q, g) = orifice_flow(area * self.open, dp, self.fluid.density.value(), VALVE_TRANSITION);
        let (back, h) = inward(area * (1.0 - self.open), -dp, &self.fluid);
        (q - back + SEAT * dp, g + h + SEAT)
    }
}

impl Element<f64> for BurstValve {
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

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        self.flow = self.law(v).0;
        // What pushes the plate over what holds it: under a constant push its stroke takes the push's root.
        let over = (at(v, 0) - at(v, 1)) / self.spring - 1.0;
        let wanted = if over > 0.0 { 0.0 } else { 1.0 };
        let quick = kn_math::det::sqrt(kn_math::det::clamp(over.abs(), 0.01, 100.0));
        self.open = travel(self.open, wanted, ctx.dt.value(), STROKES[1] / quick);
    }
}
