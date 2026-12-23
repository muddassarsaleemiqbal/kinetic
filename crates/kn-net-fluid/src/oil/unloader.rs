//! An unloading valve: it sends a pump's oil to the tank at next to no pressure once the line it watches is high enough, and lets the pump
//! work again when that line has fallen (Merritt, *Hydraulic Control Systems*, 1967, section 5.7; Parker, *Mobile hydraulic valves*,
//! unloading and accumulator charging valves).
//!
//! In a **two-stage pump**, a log splitter's or a press's, a large gear pump and a small one turn on one shaft into one line, the large one
//! through a check. The ram runs out on both; at the wood the line's pressure rises, the valve lets the large pump's oil go, and the small
//! one alone pushes on, so a small engine gives both a quick ram and a hard one. In a **charging valve** the same thing keeps a brake
//! accumulator between two pressures, with the pump idling most of the time.

use kn_net_core::stamp::{at, between};
use kn_net_core::{Ctx, Element, Node};
use kn_units::{CubicMetersPerSecond, Pascals, SquareMeters};

use super::splits::{drop, land, travel};
use crate::Fluid;

/// Its spool's whole stroke, s.
const STROKE: f64 = 0.02;

/// An unloading valve. Terminals: the pump, the tank, and the watched line, which passes no flow; or two of them.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Unloader {
    terminals: Vec<Node>,
    opens: f64,
    shuts: f64,
    area: SquareMeters,
    fluid: Fluid,
    lets: bool,
    stuck: bool,
    #[serde(default)]
    held: bool,
    open: f64,
    flow: f64,
}

impl Unloader {
    /// One from `pump` to `tank` that opens when `watched` reaches `opens` and shuts when it has fallen to `shuts`; `area` fully open.
    #[must_use]
    pub fn new(
        [pump, tank, watched]: [Node; 3],
        opens: Pascals,
        shuts: Pascals,
        area: SquareMeters,
        fluid: Fluid,
    ) -> Self {
        let (terminals, opens, shuts) = (vec![pump, tank, watched], opens.value(), shuts.value());
        Self { terminals, opens, shuts, area, fluid, lets: false, stuck: false, held: false, open: 0.0, flow: 0.0 }
    }

    /// The same watching `other` too, through an inverse shuttle: it goes by whichever is lower, as a charging valve does with the two
    /// accumulators of a brake.
    #[must_use]
    pub fn and(mut self, other: Node) -> Self {
        self.terminals.push(other);
        self
    }

    /// Sticks it where a spring left it, shut, or frees it.
    pub const fn stick(&mut self, stuck: bool) {
        self.stuck = stuck;
    }

    /// Wedges it open, or frees it.
    pub const fn hold(&mut self, open: bool) {
        self.held = open;
    }

    /// Whether it is letting its pump's oil go.
    #[must_use]
    pub const fn unloads(&self) -> bool {
        self.lets
    }

    /// The flow it lets go at the last commit.
    #[must_use]
    pub const fn flow(&self) -> CubicMetersPerSecond {
        CubicMetersPerSecond::new(self.flow)
    }
}

impl Element<f64> for Unloader {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (q, g, _) = land(self.area.value(), self.open, at(v, 0), at(v, 1), &self.fluid);
        between(flows, jac, self.terminals.len(), (0, 1), q, g);
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        self.flow = land(self.area.value(), self.open, at(v, 0), at(v, 1), &self.fluid).0;
        let watched = (2..self.terminals.len()).map(|k| drop(v, k, 1)).fold(f64::INFINITY, f64::min);
        let reached = if self.lets { watched > self.shuts } else { watched >= self.opens };
        self.lets = self.held || (reached && !self.stuck);
        self.open = travel(self.open, if self.lets { 1.0 } else { 0.0 }, ctx.dt.value(), STROKE);
    }
}
