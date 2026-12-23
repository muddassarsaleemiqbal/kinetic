//! A shuttle valve: a ball between two seats that joins the higher of two lines to a third, either way the oil flows (Merritt, *Hydraulic
//! Control Systems*, 1967, chapter 5). A brake that must stay off while either of two circuits has pressure is fed through one, and when both
//! have lost it, its oil goes back the way it came.

use kn_net_core::stamp::at;
use kn_net_core::{Ctx, Element, Node};
use kn_units::SquareMeters;

use super::splits::{land, stamp, unit};
use crate::Fluid;

/// The ball goes from one seat to the other over this much pressure between the two lines, Pa (this crate's choice): between them both are open.
const BAND: f64 = 5e4;

/// A shuttle valve. Terminals: the two lines, and what the higher of them feeds.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Shuttle {
    terminals: [Node; 3],
    area: SquareMeters,
    fluid: Fluid,
}

impl Shuttle {
    /// One from `a` or `b` to `out`, each seat opening to `area`.
    #[must_use]
    pub const fn new(terminals: [Node; 3], area: SquareMeters, fluid: Fluid) -> Self {
        Self { terminals, area, fluid }
    }
}

impl Element<f64> for Shuttle {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (a, slope) = unit(0.5 + (at(v, 0) - at(v, 1)) / BAND);
        for (line, open, moves) in [(0, a, slope / BAND), (1, 1.0 - a, -slope / BAND)] {
            let (flow, g, by) = land(self.area.value(), open, at(v, line), at(v, 2), &self.fluid);
            stamp(flows, jac, 3, (line, 2), (flow, g), &[(0, by * moves), (1, -by * moves)]);
        }
    }

    fn commit(&mut self, _: &Ctx, _: &[f64]) {}
}
