//! A pneumatic valve or orifice as ISO 6358-1:2013 (§5.2) rates it, by its sonic conductance `C` and critical
//! pressure ratio `b`. Upstream absolute pressure `p₁`, downstream `p₂`, `r = p₂ / p₁`:
//!
//! - choked, `r ≤ b`: `ṁ = ρ₀ C p₁ √(T₀ / T₁)`;
//! - subsonic, `r > b`: the same times `√(1 − ((r − b) / (1 − b))²)`.
//!
//! The subsonic ellipse's slope is infinite at `r = 1`, where no real valve's is: at a drop of a tenth of a percent
//! the flow through a valve's passages is laminar, linear in the drop. So from `r = 0.999` (this crate's choice) the
//! flow falls linearly to nothing at `r = 1` from the ellipse's value there, which keeps the law continuous and its
//! slope finite for Newton's method. Flow reverses with the pressures.

use kn_net_core::stamp::{add, at};
use kn_net_core::{Ctx, Element, Node};
use kn_units::{CubicMetersPerSecondPascal, Kelvin, KilogramsPerSecond};

use super::air::{ATMOSPHERE, REFERENCE_DENSITY, REFERENCE_TEMPERATURE};

/// The pressure ratio past which the flow is taken as laminar.
const LAMINAR: f64 = 0.999;

/// A valve between two nodes.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Valve {
    terminals: [Node; 2],
    conductance: f64,
    critical: f64,
    /// The share of its conductance open, 0 to 1.
    opening: f64,
    /// The temperature of the gas reaching it.
    temperature: f64,
    flow: f64,
}

impl Valve {
    /// A valve of sonic conductance `conductance` and critical pressure ratio `critical` between `a` and `b`, open, the
    /// gas reaching it at ISO 8778's reference temperature.
    #[must_use]
    pub fn new(a: Node, b: Node, conductance: CubicMetersPerSecondPascal, critical: f64) -> Self {
        Self {
            terminals: [a, b],
            conductance: conductance.value(),
            critical: critical.clamp(0.0, LAMINAR - 1e-3),
            opening: 1.0,
            temperature: REFERENCE_TEMPERATURE.value(),
            flow: 0.0,
        }
    }

    /// Opens it to `share` of its conductance (0 shut, 1 fully open).
    pub fn set_opening(&mut self, share: f64) {
        self.opening = share.clamp(0.0, 1.0);
    }

    /// The temperature of the gas reaching it, upstream (the network carries no temperature).
    pub fn set_temperature(&mut self, upstream: Kelvin) {
        self.temperature = upstream.value();
    }

    /// The mass flow from its first terminal to its second at the last commit.
    #[must_use]
    pub fn flow(&self) -> KilogramsPerSecond {
        KilogramsPerSecond::new(self.flow)
    }

    /// The flow's share of its choked flow at pressure ratio `r`, and its slope in `r`.
    fn share(&self, r: f64) -> (f64, f64) {
        let b = self.critical;
        let ellipse = |r: f64| {
            let x = (r - b) / (1.0 - b);
            let s = libm::sqrt((1.0 - x * x).max(0.0));
            (s, if s > 0.0 { -x / (s * (1.0 - b)) } else { 0.0 })
        };
        if r <= b {
            (1.0, 0.0)
        } else if r <= LAMINAR {
            ellipse(r)
        } else {
            let end = ellipse(LAMINAR).0 / (1.0 - LAMINAR);
            (end * (1.0 - r).max(0.0), if r < 1.0 { -end } else { 0.0 })
        }
    }

    /// The flow from upstream absolute pressure `p1` to downstream `p2`, and its slopes in each.
    fn forward(&self, p1: f64, p2: f64) -> (f64, f64, f64) {
        if p1 <= 0.0 {
            return (0.0, 0.0, 0.0);
        }
        let k = self.opening
            * REFERENCE_DENSITY.value()
            * self.conductance
            * libm::sqrt(REFERENCE_TEMPERATURE.value() / self.temperature);
        let r = (p2 / p1).max(0.0);
        let (phi, slope) = self.share(r);
        (k * p1 * phi, k * (phi - r * slope), k * slope)
    }

    /// The flow from its first terminal to its second at gauge pressures `a` and `b`, and its slopes in each.
    fn law(&self, a: f64, b: f64) -> (f64, f64, f64) {
        let (pa, pb) = (a + ATMOSPHERE.value(), b + ATMOSPHERE.value());
        if pa >= pb {
            self.forward(pa, pb)
        } else {
            let (q, d2, d1) = self.forward(pb, pa);
            (-q, -d1, -d2)
        }
    }
}

impl Element<f64> for Valve {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (q, da, db) = self.law(at(v, 0), at(v, 1));
        add(flows, 0, q);
        add(flows, 1, -q);
        add(jac, 0, da);
        add(jac, 1, db);
        add(jac, 2, -da);
        add(jac, 3, -db);
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        self.flow = self.law(at(v, 0), at(v, 1)).0;
    }
}
