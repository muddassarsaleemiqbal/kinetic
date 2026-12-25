//! A gas-charged (bladder or piston) accumulator: a gas volume `V₀` precharged to absolute pressure `p₀` is
//! squeezed by the oil let in, polytropically, `p Vₙ = const`, so above its precharge it holds
//! `V_oil = V₀ (1 − (p₀/p)^(1/n))` (absolute pressures; Esposito, *Fluid Power with Applications*, 7th ed.,
//! section 7.10; ISO 5596, hydraulic fluid power: gas-loaded accumulators). Nitrogen squeezed in a working cycle is
//! near adiabatic, `n = 1.4`; charged slowly, at the gas's own temperature, it is isothermal, `n = 1`. Below its precharge
//! it is empty, exactly; the change is smoothed by a quadratic over ±0.5 bar so Newton's method sees a continuous
//! slope. Like a chamber, it
//! keeps the oil it holds as its state, so its backward-Euler step neither makes nor loses oil.

use kn_units::{CubicMeters, Pascals};

use kn_net_core::stamp::{at, shunt};
use kn_net_core::{Ctx, Element, Node};

/// A standard atmosphere, Pa (ISO 2533): gauge zero.
const ATMOSPHERE: f64 = 101_325.0;
/// Nitrogen's polytropic exponent in a working cycle (adiabatic, its ratio of specific heats).
const ADIABATIC: f64 = 1.4;
/// The width over which it starts to fill at its precharge, Pa.
const KNEE: f64 = 5e4;

/// A gas-charged accumulator at a node.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Accumulator {
    terminals: [Node; 1],
    gas: f64,
    precharge: f64,
    /// The gas's polytropic exponent.
    exponent: f64,
    /// The oil held at the last commit, m³.
    held: f64,
}

impl Accumulator {
    /// An accumulator of gas volume `gas` precharged to `precharge` (gauge), empty, its gas squeezed adiabatically.
    #[must_use]
    pub fn new(node: Node, gas: CubicMeters, precharge: Pascals) -> Self {
        Self {
            terminals: [node],
            gas: gas.value(),
            precharge: precharge.value() + ATMOSPHERE,
            exponent: ADIABATIC,
            held: 0.0,
        }
    }

    /// The same accumulator with its gas squeezed at its own temperature (`n = 1`): charged slowly enough for the
    /// gas to give up its heat.
    #[must_use]
    pub fn isothermal(mut self) -> Self {
        self.exponent = 1.0;
        self
    }

    /// The same accumulator already pumped up to the gauge pressure `to`.
    #[must_use]
    pub fn charged(mut self, to: Pascals) -> Self {
        self.held = self.oil(to.value()).0;
        self
    }

    /// The oil it holds at gauge pressure `p`, and its derivative in `p`.
    fn oil(&self, p: f64) -> (f64, f64) {
        // The gas's pressure is the oil's once it is above the precharge: a smooth max(p_abs, p₀).
        let (over, slope) = ramp(p + ATMOSPHERE - self.precharge);
        let gas_p = self.precharge + over;
        let ratio = libm::pow(self.precharge / gas_p, 1.0 / self.exponent);
        let held = self.gas * (1.0 - ratio);
        // d/dp of V₀ (1 − (p₀/g)^(1/n)) = V₀ (p₀/g)^(1/n) / (n g) · dg/dp.
        (held, self.gas * ratio / (self.exponent * gas_p) * slope)
    }

    /// The oil it holds at the last commit.
    #[must_use]
    pub fn contents(&self) -> CubicMeters {
        CubicMeters::new(self.held)
    }
}

/// A C¹ ramp: zero below `−KNEE`, `x` above `KNEE`, the quadratic `(x + KNEE)² / 4 KNEE` between; and its slope.
fn ramp(x: f64) -> (f64, f64) {
    if x <= -KNEE {
        (0.0, 0.0)
    } else if x >= KNEE {
        (x, 1.0)
    } else {
        ((x + KNEE) * (x + KNEE) / (4.0 * KNEE), (x + KNEE) / (2.0 * KNEE))
    }
}

impl Element<f64> for Accumulator {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn stores(&self) -> bool {
        true
    }

    fn eval(&self, ctx: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (now, slope) = self.oil(at(v, 0));
        let dt = ctx.dt.value();
        shunt(flows, jac, 1, 0, (now - self.held) / dt, slope / dt);
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        self.held = self.oil(at(v, 0)).0;
    }

    fn commit_linear(&mut self, _: &Ctx, from: &[f64], v: &[f64]) {
        let (held, slope) = self.oil(at(from, 0));
        self.held = held + slope * (at(v, 0) - at(from, 0));
    }
}
