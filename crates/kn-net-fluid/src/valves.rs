//! Pressure and temperature valves: a relief valve, a check valve and a wax thermostat.
//!
//! A relief valve and a check valve open past their cracking pressure with a straight pressure-flow line
//! (the relief's override: rated flow at 10 % above cracking; Merritt, *Hydraulic Control Systems*, section 5.6),
//! smoothed over a 0.2 bar knee so Newton's method sees a continuous slope. A wax thermostat's element follows
//! the coolant's temperature with a lag and lifts its valve over a set band (SAE J1508; a typical 82 °C element is
//! open from 82 °C to fully open at 95 °C).

use kn_units::{CubicMetersPerSecond, Kelvin, Pascals, Seconds, SquareMeters};

use super::Fluid;
use super::orifice::{orifice_flow, round_transition};
use kn_net_core::stamp::{at, between};
use kn_net_core::{Ctx, Element, Node};

/// The opening knee's width, Pa.
const KNEE: f64 = 2e4;
/// `max(x, 0)` rounded over the knee, with its slope: exactly zero below it, `x²/2k` across it and `x − k/2` above. A
/// shut relief or check passes nothing but its leakage: rounded by a hyperbola, a relief 2 bar under its setting
/// passed `k²/4|x|`, half a kilopascal's worth of its rated slope, a twentieth of an engine oil pump's delivery (issue
/// #151), and a check held shut against 100 bar passed oil forward (as the counterbalance's check did, issue #49).
fn knee(x: f64) -> (f64, f64) {
    if x <= 0.0 {
        (0.0, 0.0)
    } else if x < KNEE {
        (x * x / (2.0 * KNEE), x / KNEE)
    } else {
        (x - KNEE / 2.0, 1.0)
    }
}

/// A closed valve's leakage conductance, m³/(s·Pa).
const LEAKAGE: f64 = 1e-14;

/// A pressure relief valve from its inlet to its outlet (usually the tank).
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Relief {
    terminals: [Node; 2],
    cracking: Pascals,
    slope: f64,
    rated: CubicMetersPerSecond,
    flow: CubicMetersPerSecond,
}

impl Relief {
    /// A relief valve cracking at `cracking` that passes `rated` flow at 10 % above it.
    #[must_use]
    pub fn new(inlet: Node, outlet: Node, cracking: Pascals, rated: CubicMetersPerSecond) -> Self {
        let slope = rated.value() / (0.1 * cracking.value());
        Self { terminals: [inlet, outlet], cracking, slope, rated, flow: CubicMetersPerSecond::ZERO }
    }

    fn law(&self, dp: f64) -> (f64, f64) {
        let (open, d) = knee(dp - self.cracking.value());
        (self.slope * open + LEAKAGE * dp, self.slope * d + LEAKAGE)
    }

    /// The flow it passes.
    #[must_use]
    pub fn flow(&self) -> CubicMetersPerSecond {
        self.flow
    }

    /// How far open it is, as its flow over its rated flow.
    #[must_use]
    pub fn opening(&self) -> f64 {
        self.flow / self.rated
    }

    /// Its cracking pressure.
    #[must_use]
    pub fn cracking(&self) -> Pascals {
        self.cracking
    }
}

impl Element<f64> for Relief {
    fn terminals(&self) -> &[Node] {
        &self.terminals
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
    }
}

/// A check valve: it opens past its cracking pressure from inlet to outlet and holds the other way.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Check {
    terminals: [Node; 2],
    cracking: Pascals,
    slope: f64,
    /// What gets past it shut, m³/(s·Pa).
    leaks: f64,
    flow: CubicMetersPerSecond,
}

impl Check {
    /// A check valve cracking at `cracking` that passes `rated` flow at a further 1 bar.
    #[must_use]
    pub fn new(inlet: Node, outlet: Node, cracking: Pascals, rated: CubicMetersPerSecond) -> Self {
        let slope = rated.value() / 1e5;
        Self { terminals: [inlet, outlet], cracking, slope, leaks: LEAKAGE, flow: CubicMetersPerSecond::ZERO }
    }

    /// The same with a poppet on a seat that is to hold a load: makers allow it some five drops a minute, 0.25 cm³ at 210 bar.
    #[must_use]
    pub const fn seated(mut self) -> Self {
        self.leaks = 2e-16;
        self
    }

    fn law(&self, dp: f64) -> (f64, f64) {
        let (open, d) = knee(dp - self.cracking.value());
        (self.slope * open + self.leaks * dp, self.slope * d + self.leaks)
    }

    /// The flow it passes.
    #[must_use]
    pub fn flow(&self) -> CubicMetersPerSecond {
        self.flow
    }
}

impl Element<f64> for Check {
    fn terminals(&self) -> &[Node] {
        &self.terminals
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
    }
}

/// A wax thermostat: an orifice whose area follows its wax element's temperature.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Thermostat {
    terminals: [Node; 2],
    area: SquareMeters,
    fluid: Fluid,
    opens: Kelvin,
    full: Kelvin,
    lag: Seconds,
    wax: f64,
    coolant: f64,
    /// Where it has stuck, if it has.
    stuck: Option<f64>,
    flow: CubicMetersPerSecond,
}

impl Thermostat {
    /// A thermostat of full `area` opening from `opens` to fully open at `full`, its wax lagging the coolant by
    /// time constant `lag`. It starts at ambient.
    #[must_use]
    pub fn new(
        inlet: Node,
        outlet: Node,
        area: SquareMeters,
        fluid: Fluid,
        opens: Kelvin,
        full: Kelvin,
        lag: Seconds,
    ) -> Self {
        let t = Kelvin::STANDARD_AMBIENT.value();
        Self {
            terminals: [inlet, outlet],
            area,
            fluid,
            opens,
            full,
            lag,
            wax: t,
            coolant: t,
            stuck: None,
            flow: CubicMetersPerSecond::ZERO,
        }
    }

    /// Tells it the coolant's temperature at its element (from the heat network).
    pub fn set_coolant(&mut self, t: Kelvin) {
        self.coolant = t.value();
    }

    /// Sticks it `opening` open, 0 to 1, whatever its wax does; `None` frees it.
    pub fn stick(&mut self, opening: Option<f64>) {
        self.stuck = opening.map(|x| kn_math::det::max(kn_math::det::min(x, 1.0), 0.0));
    }

    /// How far open it is, 0 to 1.
    #[must_use]
    pub fn opening(&self) -> f64 {
        if let Some(stuck) = self.stuck {
            return stuck;
        }
        let span = self.full.value() - self.opens.value();
        kn_math::det::max(kn_math::det::min((self.wax - self.opens.value()) / span, 1.0), 0.0)
    }

    /// Its wax element's temperature.
    #[must_use]
    pub fn wax(&self) -> Kelvin {
        Kelvin::new(self.wax).unwrap_or(Kelvin::STANDARD_AMBIENT)
    }

    /// The flow through it.
    #[must_use]
    pub fn flow(&self) -> CubicMetersPerSecond {
        self.flow
    }

    fn open_area(&self) -> f64 {
        self.area.value() * (self.opening() + 1e-3)
    }

    /// Its flow at pressure drop `dp` and the flow's slope: a coolant valve works at a fraction of a bar, so its
    /// laminar transition is a round hole's of its open area (issue #142).
    fn law(&self, dp: f64) -> (f64, f64) {
        let area = self.open_area();
        orifice_flow(area, dp, self.fluid.density.value(), round_transition(area, &self.fluid))
    }
}

impl Element<f64> for Thermostat {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (q, g) = self.law(at(v, 0) - at(v, 1));
        between(flows, jac, 2, (0, 1), q, g);
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        let dp = at(v, 0) - at(v, 1);
        self.flow = CubicMetersPerSecond::new(self.law(dp).0);
        // First-order lag, exact for a constant coolant temperature over the step.
        let k = libm::exp(-ctx.dt.value() / self.lag.value());
        self.wax = self.coolant + (self.wax - self.coolant) * k;
    }
}
