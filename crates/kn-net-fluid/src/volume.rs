//! A volume of liquid at a node: its compressibility stores flow, `Q = (V/β) dp/dt` (Merritt, section 2.3),
//! with cavitation below zero gauge (`compress`), integrated by backward Euler. Every hose's and chamber's volume belongs at a node as one of these.

use kn_units::{CubicMeters, Pascals};

use super::Fluid;
use super::compress::stored;
use kn_net_core::stamp::{at, shunt};
use kn_net_core::{Ctx, Element, Node};

/// A compressible volume at a node.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Volume {
    terminals: [Node; 1],
    capacitance: f64,
    previous: f64,
    /// The volume stored at `previous`: fixed through a step, so found once at its commit, not at every stamp.
    stored_before: f64,
}

impl Volume {
    /// `volume` of `fluid` at `node`, starting at zero gauge pressure.
    #[must_use]
    pub fn new(node: Node, volume: CubicMeters, fluid: Fluid) -> Self {
        let capacitance = volume.value() / fluid.bulk_modulus.value();
        Self { terminals: [node], capacitance, previous: 0.0, stored_before: stored(0.0, capacitance).0 }
    }

    /// The liquid its compressibility holds at the last commit, beyond its volume at zero gauge.
    #[must_use]
    pub fn squeezed(&self) -> CubicMeters {
        CubicMeters::new(self.stored_before)
    }

    /// Its pressure at the last commit.
    #[must_use]
    pub fn pressure(&self) -> Pascals {
        Pascals::new(self.previous)
    }
}

impl Element<f64> for Volume {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, ctx: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (now, slope) = stored(at(v, 0), self.capacitance);
        let dt = ctx.dt.value();
        shunt(flows, jac, 1, 0, (now - self.stored_before) / dt, slope / dt);
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        self.previous = at(v, 0);
        self.stored_before = stored(self.previous, self.capacitance).0;
    }

    fn commit_linear(&mut self, _: &Ctx, from: &[f64], v: &[f64]) {
        let (p0, p1) = (at(from, 0), at(v, 0));
        let (held, slope) = stored(p0, self.capacitance);
        self.stored_before = held + slope * (p1 - p0);
        self.previous = p1;
    }
}
