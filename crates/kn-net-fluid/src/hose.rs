//! A hose or pipe: Darcy-Weisbach friction, `Δp = f (L/d) ρ v² / 2`, with the friction factor by Reynolds number
//! `Re = ρ v d / μ` (White, *Fluid Mechanics*, 7th ed., sections 6.4 to 6.8):
//! - laminar below 2,300, `f = 64 / Re`, which is Hagen-Poiseuille's `Δp = 128 μ L Q / (π d⁴)` exactly;
//! - turbulent above 4,000, Haaland's explicit form of Colebrook-White, `1/√f = −1.8 log₁₀((ε/d / 3.7)^1.11 +
//!   6.9 / Re)` (Haaland, "Simple and explicit formulas for the friction factor in turbulent pipe flow", *ASME
//!   Journal of Fluids Engineering* 105, 1983), within 2 % of Colebrook-White, for a hose's drawn-tube roughness
//!   `ε` = 1.5 µm (White, table 6.1);
//! - between them a smooth blend, `f = (1 − w) 64/Re + w f_Haaland` with `w = 3t² − 2t³` over the transition.
//!
//! **What a hose's life does to it** (`docs/catalogue/fluids.md`, `hose`; decisions §871). Its rubber hardens and cracks with heat and
//! ozone, and its cover wears through where it rubs, so what it bursts at falls from its rating; past that it splits, and the oil leaves
//! through the split instead of going on. A crimp that has crept weeps a trickle, by the cube of its gap as any narrow gap does. A split
//! and a weep are an orifice to its `draining` node, the tank or the open air.
//!
//! `Δp` rises steadily with the flow through all three (checked from 1 mm to 100 mm bores), so the flow for a
//! pressure is found by Newton's method on the Reynolds number, safeguarded by bisection. A fixed `f = 0.03` once
//! stood in for all of it: the 10 mm × 2 m hose at 15 L/min (Re 1,065) then lost 0.794 bar where Hagen-Poiseuille
//! gives 0.530 bar (issue #52). Its fluid's speed `Q / A` is what the flow view draws.

use kn_units::{CubicMeters, CubicMetersPerSecond, Kelvin, Meters, MetersPerSecond, Pascals, Seconds};

use super::Fluid;
use super::orifice::{orifice_flow, round_transition};
use kn_net_core::stamp::{at, between};
use kn_net_core::{Ctx, Element, Node};

/// A hose's absolute roughness: drawn tubing (White, table 6.1), m.
pub(crate) const ROUGHNESS: f64 = 1.5e-6;
/// The Reynolds numbers between which the flow goes from laminar to turbulent (White, section 6.5).
pub(crate) const TRANSITION: [f64; 2] = [2_300.0, 4_000.0];
/// Newton's iterations on the Reynolds number, at most.
pub(crate) const ITERATIONS: usize = 60;

/// How many times its working pressure a hose bursts at when new (SAE J517: four times, tested).
const RATED: f64 = 4.0;
/// A year of rubber's life: at 70 °C and no ozone, the share of its strength a hose loses in a year, and how much of a year's heat a rise of
/// 15 K is worth (estimates fitted to makers' advice that a hose is changed at six to eight years in the heat of an engine bay).
const AGES: (f64, f64) = (0.055, 15.0);
/// What ozone of a part in a hundred million adds to that, a year (estimate of the class).
const OZONE: f64 = 0.4;
/// The strength that ageing and a chafed cover take at the worst.
const TAKES: (f64, f64) = (0.65, 0.92);
/// How much of its bore a split opens (estimate: a pinhole to a slit along it).
const SPLIT: f64 = 0.25;
/// What a crimp pulled fully out weeps, m³/s at 100 bar (estimate: a drop a second is some 5e-8).
const WEEPS: f64 = 6e-8;

/// A hose or pipe.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Hose {
    terminals: [Node; 3],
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
    /// Its fluid's density, kg/m³, and the pressure at which a hole its bore's size turns turbulent, Pa.
    #[serde(default)]
    density: f64,
    #[serde(default)]
    transition: f64,
    flow: CubicMetersPerSecond,
    pressure: Pascals,
    /// What it bursts at when new, Pa, and where a split or a weep goes.
    #[serde(default)]
    rating: f64,
    /// How far its rubber has perished, how much of its cover is worn through, and how far its crimp has crept, 0 to 1.
    #[serde(default)]
    age: f64,
    #[serde(default)]
    chafe: f64,
    #[serde(default)]
    crimp: f64,
    #[serde(default)]
    split: bool,
    #[serde(default)]
    lost: CubicMetersPerSecond,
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
            terminals: [a, b, Node::REFERENCE],
            bore,
            length,
            scale,
            flow_per_re,
            rough,
            relative,
            thick: 1.0,
            density: rho,
            transition: round_transition(area * SPLIT, &fluid),
            flow: CubicMetersPerSecond::ZERO,
            pressure: Pascals::ZERO,
            rating: 0.0,
            age: 0.0,
            chafe: 0.0,
            crimp: 0.0,
            split: false,
            lost: CubicMetersPerSecond::ZERO,
        }
    }

    /// The same hose rated to work at `working`, so that it bursts at four times it when new (SAE J517), with a split or a weep going to
    /// `drain`: its tank, or the reference node for the open air.
    #[must_use]
    pub fn rated(mut self, working: Pascals, drain: Node) -> Self {
        self.rating = (RATED * working.value()).max(0.0);
        if let Some(third) = self.terminals.get_mut(2) {
            *third = drain;
        }
        self
    }

    /// What it would burst at now: its rating less what its perished rubber and its worn cover have taken.
    #[must_use]
    pub fn strength(&self) -> Pascals {
        let left = (1.0 - TAKES.0 * self.age.clamp(0.0, 1.0)) * (1.0 - TAKES.1 * self.chafe.clamp(0.0, 1.0));
        Pascals::new(self.rating * left)
    }

    /// How far its rubber has perished, its cover is worn through and its crimp has crept, 0 to 1.
    #[must_use]
    pub const fn life(&self) -> (f64, f64, f64) {
        (self.age, self.chafe, self.crimp)
    }

    /// Whether it has split.
    #[must_use]
    pub const fn split(&self) -> bool {
        self.split
    }

    /// What its split or its crimp loses, at the last commit.
    #[must_use]
    pub const fn lost(&self) -> CubicMetersPerSecond {
        self.lost
    }

    /// Lets `time` go by at `hot` with `ozone` parts in a hundred million about it, its cover rubbing `rubs` of the way through a year of
    /// chafing and its crimp creeping `creeps` of the way out. Gives how far its rubber has perished.
    pub fn age(&mut self, hot: Kelvin, ozone: f64, (rubs, creeps): (f64, f64), time: Seconds) -> f64 {
        let years = time.value() / (365.25 * 24.0 * 3_600.0);
        let heat = libm::pow(2.0, (hot.value() - 343.15) / AGES.1);
        self.age = (self.age + years * (AGES.0 * heat + OZONE * ozone.max(0.0))).min(1.0);
        self.chafe = (self.chafe + years * rubs.max(0.0)).min(1.0);
        self.crimp = (self.crimp + years * creeps.max(0.0)).min(1.0);
        self.age
    }

    /// Splits it by hand, as a nail through it does.
    pub const fn cut(&mut self) {
        self.split = true;
    }

    /// A new hose of the same make.
    pub const fn renew(&mut self) {
        (self.age, self.chafe, self.crimp, self.split) = (0.0, 0.0, 0.0, false);
    }

    /// What leaves through its split or its crimp at `p` above its drain, and the derivative.
    fn leaking(&self, p: f64) -> (f64, f64) {
        let d = self.bore.value();
        let area = if self.split { SPLIT * core::f64::consts::PI * d * d / 4.0 } else { 0.0 };
        let (q, dq) = orifice_flow(area, p, self.density, self.transition);
        // A crept crimp weeps by the cube of its gap.
        let g = WEEPS / 1e7 * self.crimp * self.crimp * self.crimp;
        (q + g * p, dq + g)
    }

    /// The volume its swelling holds at `p` beyond its own, by a hose's compliance of some 0.6 % of its volume a hundred bar (estimate of
    /// the class, from the softening a long hose puts in a brake pedal).
    #[must_use]
    pub fn swell(&self, p: Pascals) -> CubicMeters {
        let d = self.bore.value();
        let volume = core::f64::consts::PI * d * d / 4.0 * self.length.value();
        CubicMeters::new(volume * 6e-3 * p.value() / 1e7)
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
        between(flows, jac, 3, (0, 1), q, g);
        // A sound hose loses nothing.
        if self.split || self.crimp > 0.0 {
            let (lost, slope) = self.leaking(at(v, 1) - at(v, 2));
            between(flows, jac, 3, (1, 2), lost, slope);
        }
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        self.flow = CubicMetersPerSecond::new(self.law(at(v, 0) - at(v, 1)).0);
        self.pressure = Pascals::new(0.5 * (at(v, 0) + at(v, 1)));
        self.lost = CubicMetersPerSecond::new(self.leaking(at(v, 1) - at(v, 2)).0);
        let strength = self.strength().value();
        if strength > 0.0 && self.pressure.value() > strength {
            self.split = true;
        }
    }
}
