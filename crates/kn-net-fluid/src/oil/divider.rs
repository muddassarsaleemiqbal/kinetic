//! A flow divider: a spool that sends equal shares of one flow to two loads whatever each of them takes (Merritt, *Hydraulic Control
//! Systems*, 1967, section 5.7; Parker, *Mobile hydraulic valves*, flow divider valves).
//!
//! The flow parts through two equal fixed orifices, put in the network as two [`Orifice`](crate::Orifice)s. A floating spool stands
//! between their far sides: the side whose orifice has let less through stands higher, and pushes the spool so that its own way out opens
//! and the other's closes, until both orifices drop the same and so pass the same. The lighter load's oil is throttled down to the heavier
//! one's pressure, so a divider that lifts one heavy corner and one light one heats its oil by the difference.

use kn_net_core::stamp::at;
use kn_net_core::{Ctx, Element, Node};
use kn_units::{CubicMetersPerSecond, SquareMeters};

use super::splits::{drop, land, stamp, unit};
use crate::Fluid;

/// Its spool goes from one end to the other over this much pressure, Pa (0.5 bar either way of level; this crate's choice).
const BAND: f64 = 1e5;

/// A flow divider's spool. Terminals: behind the first orifice, behind the second, the first load, the second load.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct DividerSpool {
    terminals: [Node; 4],
    area: SquareMeters,
    fluid: Fluid,
    flows: [f64; 2],
}

impl DividerSpool {
    /// One from behind the two orifices to the two loads, each way out opening to `area`.
    #[must_use]
    pub const fn new(behind: [Node; 2], loads: [Node; 2], area: SquareMeters, fluid: Fluid) -> Self {
        let ([a, b], [c, d]) = (behind, loads);
        Self { terminals: [a, b, c, d], area, fluid, flows: [0.0; 2] }
    }

    /// The first way's opening, 0 to 1, the second's being the rest, and its slope in the first side's pressure over the second's.
    fn first(v: &[f64]) -> (f64, f64) {
        let (s, d) = unit(0.5 + drop(v, 0, 1) / BAND);
        (s, d / BAND)
    }

    /// The flow to each load at the last commit.
    #[must_use]
    pub fn flows(&self) -> [CubicMetersPerSecond; 2] {
        self.flows.map(CubicMetersPerSecond::new)
    }
}

impl Element<f64> for DividerSpool {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (s, d) = Self::first(v);
        for (k, open, d) in [(0, s, d), (1, 1.0 - s, -d)] {
            let (q, g, by) = land(self.area.value(), open, at(v, k), at(v, k + 2), &self.fluid);
            stamp(flows, jac, 4, (k, k + 2), (q, g), &[(0, by * d), (1, -by * d)]);
        }
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        let s = Self::first(v).0;
        self.flows = [(0, s), (1, 1.0 - s)]
            .map(|(k, open)| land(self.area.value(), open, at(v, k), at(v, k + 2), &self.fluid).0);
    }
}
