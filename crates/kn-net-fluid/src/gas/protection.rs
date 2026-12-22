//! A multi-circuit protection valve: one compressor's air shared among a vehicle's circuits, so that one that bursts
//! does not take the others with it (UN ECE Regulation 13, §5.2.1.18 and annex 7, asks it of energy stores fed from one
//! source; WABCO's 934 7 series and Knorr's AE 46 are such).
//!
//! Each circuit has an overflow valve: a diaphragm of area `A` under a spring, seated on a ring that leaves its inlet a
//! share `r` of it and its circuit the rest. Shut, it lifts when
//!
//! `r p₁ + (1 − r) p₂ > p_c`, `p_c` the spring's force over the whole area,
//!
//! so an empty circuit opens at `p_c / r` and one that still holds air sooner. Open, both sides are at one pressure and
//! it shuts at `p_c`. A burst circuit then drains the others through its open valve no further than `p_c`, where it
//! shuts; and from there the compressor fills the sound ones first, up to the `p_c / r` at which the burst one's valve
//! lifts again and blows the rest away. Air passes an open valve either way, as through the makers' valves for the two
//! service circuits; one with a check valve in it, as the trailer's and the parking brakes' have, passes it out only.

use kn_net_core::stamp::{add, at};
use kn_net_core::{Ctx, Element, Node};
use kn_units::{CubicMetersPerSecondPascal, KilogramsPerSecond, Pascals};

use super::orifice::Orifice;
use super::relay::BAND;

/// One circuit's overflow valve.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Overflow {
    /// The gauge pressure it shuts at.
    pub closing: Pascals,
    /// The gauge pressure it opens at with its circuit empty, above `closing`.
    pub opening: Pascals,
    /// Whether a check valve keeps its circuit's air from coming back.
    pub check: bool,
}

/// A protection valve between an inlet and up to four circuits.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct ProtectionValve {
    /// The inlet, then its circuits.
    terminals: Vec<Node>,
    circuits: Vec<Overflow>,
    orifice: Orifice,
    flows: Vec<f64>,
}

impl ProtectionValve {
    /// From `inlet` to each circuit's node through an overflow valve of its own, each of sonic conductance `conductance`
    /// and critical pressure ratio `critical`.
    #[must_use]
    pub fn new(
        inlet: Node,
        circuits: &[(Node, Overflow)],
        conductance: CubicMetersPerSecondPascal,
        critical: f64,
    ) -> Self {
        Self {
            terminals: core::iter::once(inlet).chain(circuits.iter().map(|c| c.0)).collect(),
            circuits: circuits.iter().map(|c| c.1).collect(),
            orifice: Orifice::new(conductance, critical),
            flows: vec![0.0; circuits.len()],
        }
    }

    /// The mass flow into each circuit at the last commit.
    pub fn flows(&self) -> impl Iterator<Item = KilogramsPerSecond> + '_ {
        self.flows.iter().map(|&q| KilogramsPerSecond::new(q))
    }

    /// The flow into a circuit at inlet and circuit pressures `a` and `b`, and its slopes in each.
    fn law(&self, circuit: &Overflow, a: f64, b: f64) -> [f64; 3] {
        let (closing, opening) = (circuit.closing.value(), circuit.opening.value());
        let share = if opening > closing { closing / opening } else { 1.0 };
        let lift = (share * a + (1.0 - share) * b - closing) / BAND;
        let (open, slope) = if lift <= 0.0 {
            (0.0, 0.0)
        } else if lift >= 1.0 {
            (1.0, 0.0)
        } else {
            (lift, 1.0 / BAND)
        };
        let (q, qa, qb) = if circuit.check { self.orifice.one_way(a, b) } else { self.orifice.law(a, b) };
        [open * q, open * qa + slope * share * q, open * qb + slope * (1.0 - share) * q]
    }
}

impl Element<f64> for ProtectionValve {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let n = self.terminals.len();
        for (k, circuit) in self.circuits.iter().enumerate() {
            let i = k + 1;
            let [q, by_inlet, by_circuit] = self.law(circuit, at(v, 0), at(v, i));
            add(flows, 0, q);
            add(flows, i, -q);
            add(jac, 0, by_inlet);
            add(jac, i, by_circuit);
            add(jac, i * n, -by_inlet);
            add(jac, i * n + i, -by_circuit);
        }
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        let now: Vec<f64> =
            self.circuits.iter().enumerate().map(|(k, c)| self.law(c, at(v, 0), at(v, k + 1))[0]).collect();
        self.flows = now;
    }
}
