//! A safety valve: a disc held on its seat by a spring, which the gas throws open at its set pressure and which falls shut
//! again some way under it, so that it roars and does not chatter (EN ISO 4126-1: open within 10 % over its set pressure
//! and shut again at most 10 % under it, for a valve that pops). Rust or paint can hold its disc down.

use kn_net_core::stamp::{at, shunt};
use kn_net_core::{Ctx, Element, Node};
use kn_units::{CubicMetersPerSecondPascal, KilogramsPerSecond, Pascals};

use super::air::ATMOSPHERE;
use super::orifice::Orifice;

/// How far under its set pressure it falls shut.
const FALLS: f64 = 0.9;

/// A safety valve from a node to the atmosphere.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct SafetyValve {
    terminals: [Node; 1],
    orifice: Orifice,
    set: f64,
    open: bool,
    /// Whether its disc is stuck on its seat.
    pub seized: bool,
    flow: f64,
}

impl SafetyValve {
    /// On `node`, set to the gauge pressure `set`, of sonic conductance `conductance` lifted and critical pressure ratio
    /// `critical`.
    #[must_use]
    pub fn new(node: Node, set: Pascals, conductance: CubicMetersPerSecondPascal, critical: f64) -> Self {
        let orifice = Orifice::new(conductance, critical);
        Self { terminals: [node], orifice, set: set.value(), open: false, seized: false, flow: 0.0 }
    }

    /// One that lets out `flow` at 1.1 of its `set` pressure, as its plate says it must.
    #[must_use]
    pub fn passing(node: Node, set: Pascals, flow: KilogramsPerSecond) -> Self {
        // Choked, `ṁ = C ρ₀ p₁` with `p₁` absolute (ISO 6358).
        let over = 1.1 * set.value() + ATMOSPHERE.value();
        let sonic = flow.value() / (super::air::REFERENCE_DENSITY.value() * over);
        Self::new(node, set, CubicMetersPerSecondPascal::new(sonic), 0.35)
    }

    /// Whether it is blowing.
    #[must_use]
    pub const fn open(&self) -> bool {
        self.open
    }

    /// What it let out at the last commit.
    #[must_use]
    pub const fn flow(&self) -> KilogramsPerSecond {
        KilogramsPerSecond::new(self.flow)
    }
}

impl Element<f64> for SafetyValve {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        if self.open {
            let (m, slope, _) = self.orifice.law(at(v, 0), 0.0);
            shunt(flows, jac, 1, 0, m, slope);
        }
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        let p = at(v, 0);
        self.flow = if self.open { self.orifice.law(p, 0.0).0 } else { 0.0 };
        if self.seized || p <= FALLS * self.set {
            self.open = false;
        } else if p >= self.set {
            self.open = true;
        }
    }
}
