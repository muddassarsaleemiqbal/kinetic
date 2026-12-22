//! A hose or pipe: Darcy-Weisbach friction, `Δp = f (L/d) ρ v² / 2`, with the friction factor by Reynolds number
//! `Re = ρ v d / μ` (White, *Fluid Mechanics*, 7th ed., sections 6.4 to 6.8):
//! - laminar below 2,300, `f = 64 / Re`, which is Hagen-Poiseuille's `Δp = 128 μ L Q / (π d⁴)` exactly;
//! - turbulent above 4,000, Haaland's explicit form of Colebrook-White, `1/√f = −1.8 log₁₀((ε/d / 3.7)^1.11 +
//!   6.9 / Re)` (Haaland, "Simple and explicit formulas for the friction factor in turbulent pipe flow", *ASME
//!   Journal of Fluids Engineering* 105, 1983), within 2 % of Colebrook-White, for a hose's drawn-tube roughness
//!   `ε` = 1.5 µm (White, table 6.1);
//! - between them a smooth blend, `f = (1 − w) 64/Re + w f_Haaland` with `w = 3t² − 2t³` over the transition.
//!
//! `Δp` rises steadily with the flow through all three (checked from 1 mm to 100 mm bores), so the flow for a
//! pressure is found by Newton's method on the Reynolds number, safeguarded by bisection. A fixed `f = 0.03` once
//! stood in for all of it: the 10 mm × 2 m hose at 15 L/min (Re 1,065) then lost 0.794 bar where Hagen-Poiseuille
//! gives 0.530 bar (issue #52). Its fluid's speed `Q / A` is what the flow view draws.

use kn_units::{CubicMetersPerSecond, Meters, MetersPerSecond, Pascals};

use super::Fluid;
use kn_net_core::stamp::{at, between};
use kn_net_core::{Ctx, Element, Node};

/// A hose's absolute roughness: drawn tubing (White, table 6.1), m.
pub(crate) const ROUGHNESS: f64 = 1.5e-6;
/// The Reynolds numbers between which the flow goes from laminar to turbulent (White, section 6.5).
pub(crate) const TRANSITION: [f64; 2] = [2_300.0, 4_000.0];
/// Newton's iterations on the Reynolds number, at most.
pub(crate) const ITERATIONS: usize = 60;

/// A hose or pipe.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Hose {
    terminals: [Node; 2],
    bore: Meters,
    length: Meters,
    /// `Δp = scale · φ(Re)`, `φ = f Re²`: `(L/d) ρ / (2 A²) · s²`.
    scale: f64,
    /// `Q = flow_per_re · Re`: `π d μ / (4 ρ)`.
    flow_per_re: f64,
    /// `(ε/d / 3.7)^1.11`, Haaland's roughness term.
    rough: f64,
    /// `ε/d / 3.7`, Colebrook-White's, for the first guess at a turbulent flow.
    relative: f64,
    /// The liquid's viscosity over the one it was made for: `Re` counts in that one's.
    #[serde(default = "same")]
    thick: f64,
    flow: CubicMetersPerSecond,
    pressure: Pascals,
}

const fn same() -> f64 {
    1.0
}

/// The friction factor and its derivative in the Reynolds number, for Haaland's roughness term `rough`.
fn friction(re: f64, rough: f64) -> (f64, f64) {
    let laminar = (64.0 / re, -64.0 / (re * re));
    if re <= TRANSITION[0] {
        return laminar;
    }
    let u = rough + 6.9 / re;
    let lg = libm::log10(u);
    let f = 1.0 / (3.24 * lg * lg);
    let dlg = -6.9 / (re * re * u * core::f64::consts::LN_10);
    let turbulent = (f, -2.0 / (3.24 * lg * lg * lg) * dlg);
    if re >= TRANSITION[1] {
        return turbulent;
    }
    let span = TRANSITION[1] - TRANSITION[0];
    let t = (re - TRANSITION[0]) / span;
    let (w, dw) = (t * t * (3.0 - 2.0 * t), 6.0 * t * (1.0 - t) / span);
    ((1.0 - w) * laminar.0 + w * turbulent.0, (1.0 - w) * laminar.1 + w * turbulent.1 + dw * (turbulent.0 - laminar.0))
}

/// `φ = f Re²` and its derivative.
pub(crate) fn phi(re: f64, rough: f64) -> (f64, f64) {
    if re <= TRANSITION[0] {
        return (64.0 * re, 64.0);
    }
    let (f, df) = friction(re, rough);
    (f * re * re, df * re * re + 2.0 * f * re)
}

impl Hose {
    /// A hose of inside diameter `bore` and `length` carrying `fluid`.
    #[must_use]
    pub fn new(a: Node, b: Node, bore: Meters, length: Meters, fluid: Fluid) -> Self {
        let (d, l) = (bore.value(), length.value());
        let (rho, mu) = (fluid.density.value(), fluid.viscosity.value());
        let area = core::f64::consts::PI * d * d / 4.0;
        let flow_per_re = core::f64::consts::PI * d * mu / (4.0 * rho);
        let scale = l / d * rho / (2.0 * area * area) * flow_per_re * flow_per_re;
        let relative = ROUGHNESS / d / 3.7;
        let rough = libm::pow(relative, 1.11);
        Self {
            terminals: [a, b],
            bore,
            length,
            scale,
            flow_per_re,
            rough,
            relative,
            thick: 1.0,
            flow: CubicMetersPerSecond::ZERO,
            pressure: Pascals::ZERO,
        }
    }

    /// The flow for a pressure drop `dp` and its derivative in `dp`.
    fn law(&self, dp: f64) -> (f64, f64) {
        if !(self.scale > 0.0 && self.flow_per_re > 0.0) {
            return (0.0, 0.0);
        }
        // `Δp = scale φ(Re)` and `Q = flow_per_re Re` go as the viscosity's square and as the viscosity.
        let (scale, flow_per_re) = (self.scale * self.thick * self.thick, self.flow_per_re * self.thick);
        let target = dp.abs() / scale;
        // Laminar: φ = 64 Re, solved at once.
        let mut re = target / 64.0;
        if re > TRANSITION[0] {
            // φ rises steadily: bracket it, then Newton's method kept inside the bracket.
            let (mut lo, mut hi) = (TRANSITION[0], kn_math::det::max(re, TRANSITION[1]));
            for _ in 0..ITERATIONS {
                if phi(hi, self.rough).0 >= target {
                    break;
                }
                lo = hi;
                hi *= 2.0;
            }
            // The first guess from Colebrook-White, explicit in the Kármán number `Re √f = √φ`:
            // `Re = √φ / √f` with `1/√f = −2 log₁₀(ε/d / 3.7 + 2.51 / √φ)` (White, section 6.7). Haaland's law is
            // within 2 % of it, so Newton's method starts beside its answer: 4 iterations, a `log10` each, from
            // Re 4,000 to 500,000 in 8 to 25 mm bores, where it took 6 to 11 from the bracket's middle.
            let karman = libm::sqrt(target);
            let guess = -2.0 * karman * libm::log10(self.relative + 2.51 / karman);
            re = if guess > lo && guess < hi { guess } else { 0.5 * (lo + hi) };
            for _ in 0..ITERATIONS {
                let (p, dp_re) = phi(re, self.rough);
                if p < target {
                    lo = re
                } else {
                    hi = re
                }
                let step = (p - target) / dp_re;
                // Converged on Newton's own step, before the bracket is consulted: a step landing exactly on the
                // answer made it the bracket's end, the next Newton point was then not inside it, and the search
                // bisected away from the answer and back, 35 to 53 iterations where 4 sufficed.
                if step.abs() <= 1e-14 * re {
                    re -= step;
                    break;
                }
                let next = re - step;
                re = if next > lo && next < hi { next } else { 0.5 * (lo + hi) };
            }
        }
        let slope = phi(re, self.rough).1;
        (dp.signum() * flow_per_re * re, flow_per_re / (scale * slope))
    }

    /// The flow from its first end to its second.
    #[must_use]
    pub fn flow(&self) -> CubicMetersPerSecond {
        self.flow
    }

    /// The fluid's mean speed along it, first end to second.
    #[must_use]
    pub fn velocity(&self) -> MetersPerSecond {
        let d = self.bore.value();
        MetersPerSecond::new(self.flow.value() / (core::f64::consts::PI * d * d / 4.0))
    }

    /// The mean of its two ends' pressures.
    #[must_use]
    pub fn pressure(&self) -> Pascals {
        self.pressure
    }

    /// Its length.
    #[must_use]
    pub fn length(&self) -> Meters {
        self.length
    }

    /// Its bore.
    #[must_use]
    pub fn bore(&self) -> Meters {
        self.bore
    }
}

impl Element<f64> for Hose {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn set_viscosity(&mut self, ratio: f64) {
        if ratio.is_finite() && ratio > 0.0 {
            self.thick = ratio;
        }
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (q, g) = self.law(at(v, 0) - at(v, 1));
        between(flows, jac, 2, (0, 1), q, g);
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        self.flow = CubicMetersPerSecond::new(self.law(at(v, 0) - at(v, 1)).0);
        self.pressure = Pascals::new(0.5 * (at(v, 0) + at(v, 1)));
    }
}
