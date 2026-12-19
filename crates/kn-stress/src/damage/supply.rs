//! A working vehicle's hydraulic supply as its lines see it: an engine-driven pump behind its compensator, holding its
//! line at a set pressure with a droop, `Q = G (p_set − p)` (a pressure-compensated pump's flat curve; Merritt,
//! *Hydraulic Control Systems*, §5.5). A stand-in for the pump and its shaft, so a fleet's lines are held without a
//! drivetrain under each.

use kn_net_core::stamp::{at, shunt};
use kn_net_core::{Ctx, Element, Node};

/// A held supply on one line.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Supply {
    terminals: [Node; 1],
    set: f64,
    droop: f64,
}

impl Supply {
    /// Holds `line` at `set` Pa, giving `droop` m³/(s·Pa) per pascal it falls short.
    #[must_use]
    pub const fn new(line: Node, set: f64, droop: f64) -> Self {
        Self { terminals: [line], set, droop }
    }
}

impl Element<f64> for Supply {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let out = self.droop * (at(v, 0) - self.set);
        shunt(flows, jac, 1, 0, out, self.droop);
    }
}
