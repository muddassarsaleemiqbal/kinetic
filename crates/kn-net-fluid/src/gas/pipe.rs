//! A pipe or hose carrying gas, isothermal along its length, with the momentum of the gas in it:
//!
//! `p₁ − p₂ = (L / A) dṁ/dt + (ṁ |ṁ| f L / (2 d) + ṁ² ln(p₁ / p₂)) / (ρ̄ A²)`,
//!
//! `ρ̄ = (p₁ + p₂) / (2 R T)` the mean density (absolute pressures), `f` the Darcy friction factor at
//! `Re = |ṁ| d / (μ A)` as the liquid hose finds it (laminar, Haaland, and the blend between; `hose.rs`), the logarithm
//! the gas's acceleration as it expands. Steady, it is exactly the isothermal compressible pipe equation
//! `(p₁² − p₂²) / (2 R T) = G² (f L / (2 d) + ln(p₁ / p₂))`, since `p₁² − p₂² = 2 p̄ (p₁ − p₂)` (White, *Fluid
//! Mechanics*, §9.7; Crane Technical Paper No. 410, §1.3). The first term is the column's inertia (the lumped
//! momentum equation of a line, as a transmission line's inductance), so a train of pipes and receivers carries a pressure
//! wave at about the speed of sound, as a brake pipe does, rather than diffusing it. It holds no gas itself: its volume
//! belongs at its nodes as receivers. Each step solves for the flow by Newton's method kept inside a bracket (the
//! residual rises steadily with the flow), backward Euler in the inertia.

use kn_net_core::stamp::{add, at};
use kn_net_core::{Ctx, Element, Node};
use kn_units::{Kelvin, KilogramsPerSecond, Meters};

use super::air::{ATMOSPHERE, Gas};
use crate::hose::{ITERATIONS, ROUGHNESS, phi};

/// A gas line between two nodes.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Pipe {
    terminals: [Node; 2],
    /// `L / A`.
    inertance: f64,
    /// `L / (2 d)`.
    reach: f64,
    /// `A²`.
    area2: f64,
    /// `R T`.
    rt: f64,
    /// `μ A / d`: the flow at a Reynolds number of one.
    per_re: f64,
    /// Haaland's roughness term, `(ε/d / 3.7)^1.11`.
    rough: f64,
    flow: f64,
    /// Cut through (a hose parted): it carries nothing.
    severed: bool,
}

/// The pressures a line sees, absolute, and what the flow's residual needs of them.
#[derive(Clone, Copy)]
struct Ends {
    p1: f64,
    p2: f64,
    /// `1 / (ρ̄ A²)`.
    b: f64,
    /// `ln(p₁ / p₂)`.
    expand: f64,
}

impl Pipe {
    /// A line of inside diameter `bore` and `length` carrying `gas` at `temperature`, drawn tube inside, at rest.
    #[must_use]
    pub fn new(a: Node, b: Node, (bore, length): (Meters, Meters), gas: Gas, temperature: Kelvin) -> Self {
        let (d, l, mu) = (bore.value(), length.value(), gas.viscosity.value());
        let area = core::f64::consts::PI * d * d / 4.0;
        Self {
            terminals: [a, b],
            inertance: l / area,
            reach: l / (2.0 * d),
            area2: area * area,
            rt: gas.constant.value() * temperature.value(),
            per_re: mu * area / d,
            rough: libm::pow(ROUGHNESS / d / 3.7, 1.11),
            flow: 0.0,
            severed: false,
        }
    }

    /// Cuts it through, as a parted hose is, or joins it again; either way the gas in it comes to rest.
    pub fn set_severed(&mut self, severed: bool) {
        self.severed = severed;
        self.flow = 0.0;
    }

    /// Whether it is cut through.
    #[must_use]
    pub const fn severed(&self) -> bool {
        self.severed
    }

    /// The mass flow from its first end to its second at the last commit.
    #[must_use]
    pub fn flow(&self) -> KilogramsPerSecond {
        KilogramsPerSecond::new(self.flow)
    }

    /// `ṁ |ṁ| f L / (2 d) + ṁ² ln(p₁/p₂)` at flow `m`, and its slope in `m`.
    fn loss(&self, m: f64, expand: f64) -> (f64, f64) {
        let re = m.abs() / self.per_re;
        let (p, dp) = phi(re, self.rough);
        let k = self.per_re * self.per_re * self.reach;
        // `ṁ |ṁ| f = (μ A/d)² φ(Re)` with its sign; `d/dṁ = (μ A/d) φ'(Re)`.
        (m.signum() * k * p + m * m * expand, self.per_re * self.reach * dp + 2.0 * m * expand)
    }

    /// The step's residual at flow `m`, `(L/A)(ṁ − ṁ₀)/dt + b loss − Δp`, and its slope in `m`.
    fn residual(&self, m: f64, ends: Ends, dt: f64) -> (f64, f64) {
        let (loss, slope) = self.loss(m, ends.expand);
        let inertia = self.inertance / dt;
        (inertia * (m - self.flow) + ends.b * loss - (ends.p1 - ends.p2), inertia + ends.b * slope)
    }

    /// The flow that ends the step at the ends' pressures.
    fn solve(&self, ends: Ends, dt: f64) -> f64 {
        // The residual rises with the flow (the inertia outweighs the expansion's fall): bracket its zero from the
        // last flow, then Newton's method inside the bracket.
        let (mut lo, mut hi) = (self.flow, self.flow);
        let mut span = kn_math::det::max(self.flow.abs(), 1e-6);
        for _ in 0..ITERATIONS {
            if self.residual(lo, ends, dt).0 <= 0.0 {
                break;
            }
            lo -= span;
            span *= 2.0;
        }
        span = kn_math::det::max(self.flow.abs(), 1e-6);
        for _ in 0..ITERATIONS {
            if self.residual(hi, ends, dt).0 >= 0.0 {
                break;
            }
            hi += span;
            span *= 2.0;
        }
        let mut m = self.flow.clamp(lo, hi);
        for _ in 0..ITERATIONS {
            let (r, slope) = self.residual(m, ends, dt);
            if r < 0.0 {
                lo = m;
            } else {
                hi = m;
            }
            let step = if slope > 0.0 { r / slope } else { f64::INFINITY };
            if step.abs() <= 1e-14 * kn_math::det::max(m.abs(), 1e-9) {
                return m - step;
            }
            let next = m - step;
            m = if next > lo && next < hi { next } else { 0.5 * (lo + hi) };
            if hi - lo <= 1e-15 * kn_math::det::max(m.abs(), 1e-9) {
                break;
            }
        }
        m
    }

    /// The flow from its first end to its second over a step of `dt` ending at gauge pressures `a` and `b`, and its
    /// slopes in each.
    fn law(&self, a: f64, b: f64, dt: f64) -> (f64, f64, f64) {
        let (p1, p2) = (a + ATMOSPHERE.value(), b + ATMOSPHERE.value());
        if self.severed || p1 <= 0.0 || p2 <= 0.0 || dt <= 0.0 {
            return (0.0, 0.0, 0.0);
        }
        let sum = p1 + p2;
        let ends = Ends { p1, p2, b: 2.0 * self.rt / (sum * self.area2), expand: libm::log(p1 / p2) };
        let m = self.solve(ends, dt);
        let slope = self.residual(m, ends, dt).1;
        let (loss, _) = self.loss(m, ends.expand);
        // `R(ṁ, p) = 0`: `dṁ/dp = −(∂R/∂p) / (∂R/∂ṁ)`, `b` falling as the mean pressure rises.
        let r1 = -ends.b / sum * loss + ends.b * m * m / p1 - 1.0;
        let r2 = -ends.b / sum * loss - ends.b * m * m / p2 + 1.0;
        (m, -r1 / slope, -r2 / slope)
    }
}

impl Element<f64> for Pipe {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, ctx: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (q, da, db) = self.law(at(v, 0), at(v, 1), ctx.dt.value());
        add(flows, 0, q);
        add(flows, 1, -q);
        add(jac, 0, da);
        add(jac, 1, db);
        add(jac, 2, -da);
        add(jac, 3, -db);
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        self.flow = self.law(at(v, 0), at(v, 1), ctx.dt.value()).0;
    }
}
