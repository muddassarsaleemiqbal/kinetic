//! The couplings against hand values: WR-05's leak and burst, WR-02's vapour lock and WR-08's relay.

mod brake;
mod centre_joint;
mod flange;
mod flex;
mod hose;
mod judder;
mod nuts;
mod pin;
mod relay;
mod roller;
mod rust;
mod seized;
mod stud;
mod welds;
mod workshop;

use kn_net_core::stamp::{at, shunt};
use kn_net_core::{Ctx, Element, Node};

fn close(actual: f64, expected: f64, tolerance: f64) -> bool {
    (actual / expected - 1.0).abs() <= tolerance
}

/// A test source: a pressure `target` behind a conductance, or a fixed flow pushed into its node.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
struct Source {
    terminals: [Node; 1],
    target: f64,
    conductance: f64,
    push: f64,
}

impl Source {
    fn held(node: Node, target: f64, conductance: f64) -> Self {
        Self { terminals: [node], target, conductance, push: 0.0 }
    }

    fn pushing(node: Node) -> Self {
        Self { terminals: [node], target: 0.0, conductance: 0.0, push: 0.0 }
    }
}

impl Element<f64> for Source {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let out = self.conductance * (at(v, 0) - self.target) - self.push;
        shunt(flows, jac, 1, 0, out, self.conductance);
    }
}
