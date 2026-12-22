//! A fault: a bolted (near-zero resistance) short between phases or from a phase to earth (IEC 60909-0's
//! balanced three-phase and line-to-earth short circuits).

use kn_math::Complex;
use kn_units::{Amps, Ohms};

use kn_net_core::stamp::{at, between};
use kn_net_core::{Ctx, Element, Node};

/// Which fault is applied.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum FaultKind {
    /// No fault.
    None,
    /// The three phases joined.
    ThreePhase,
    /// Phase A to the earth terminal.
    LineToEarth,
}

/// A fault point. Terminals: a, b, c and earth (or the protective conductor).
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Fault {
    terminals: [Node; 4],
    /// The fault applied.
    pub kind: FaultKind,
    resistance: Ohms,
    currents: [Complex; 3],
}

impl Fault {
    /// A fault point, clear, with a bolted fault's 1 µΩ.
    #[must_use]
    pub fn new(terminals: [Node; 4]) -> Self {
        Self { terminals, kind: FaultKind::None, resistance: Ohms::new(1e-6), currents: [Complex::ZERO; 3] }
    }

    /// The same with `resistance` in each of its branches: a winding burnt through somewhere along it, not at its end.
    #[must_use]
    pub fn through(self, resistance: Ohms) -> Self {
        Self { resistance, ..self }
    }

    /// The branches it closes: terminal pairs.
    fn branches(&self) -> &'static [(usize, usize)] {
        match self.kind {
            FaultKind::None => &[],
            // A delta of three conductances is a bolted three-phase short with no current to earth.
            FaultKind::ThreePhase => &[(0, 1), (1, 2), (2, 0)],
            FaultKind::LineToEarth => &[(0, 3)],
        }
    }

    /// The fault current in each phase (RMS).
    #[must_use]
    pub fn currents(&self) -> [Amps; 3] {
        self.currents.map(|c| Amps::new(c.abs()))
    }
}

impl Element<Complex> for Fault {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn eval(&self, _: &Ctx, v: &[Complex], flows: &mut [Complex], jac: &mut [Complex]) {
        let y = Complex::real(1.0 / self.resistance.value());
        for &(p, q) in self.branches() {
            between(flows, jac, 4, (p, q), (at(v, p) - at(v, q)) * y, y);
        }
    }

    // Its commit is a function of its potentials and the step alone (exact latency).
    fn steady(&self) -> bool {
        true
    }

    // Exact latency: its stamp reads its kind; its resistance is fixed.
    fn stamp_key(&self) -> Option<u64> {
        Some(match self.kind {
            FaultKind::None => 0,
            FaultKind::ThreePhase => 1,
            FaultKind::LineToEarth => 2,
        })
    }

    fn commit(&mut self, _: &Ctx, v: &[Complex]) {
        let y = 1.0 / self.resistance.value();
        self.currents = [Complex::ZERO; 3];
        for &(p, q) in self.branches() {
            let i = (at(v, p) - at(v, q)).scale(y);
            if let Some(c) = self.currents.get_mut(p) {
                *c += i;
            }
            if let Some(c) = self.currents.get_mut(q) {
                *c -= i;
            }
        }
    }
}
