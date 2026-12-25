//! A receiver: a rigid volume of gas at a node, its mass and its temperature its state. Mass flow in at the node fills
//! it; the first law for the open volume sets its pressure (Moran and Shapiro, *Fundamentals of Engineering
//! Thermodynamics*, §4.11, transient filling and emptying of a rigid tank):
//!
//! `V / (γ − 1) dp/dt = c_p T_s ṁ + U A (T_a − T)`,
//!
//! `T_s` the temperature of the gas crossing in (the supply's `T_in` filling, its own `T` emptying), `T_a` the walls'
//! surroundings. Its temperature is then `T = p V / (m R)`. Insulated walls (`U A = 0`) give the adiabatic fill, whose
//! pressure rises `γ` times as fast as the isothermal one; isothermal walls hold `T` and the store is `V / (R T)`, as a
//! slow fill or a long line is (Beater, *Pneumatic Drives*, §2.3). Integrated by backward Euler at the walls' heat and
//! the source temperature of the step's start, so each step is a linear store in the pressure.

use kn_net_core::stamp::{at, shunt};
use kn_net_core::{Ctx, Element, Node};
use kn_units::{CubicMeters, Kelvin, Kilograms, Pascals, WattsPerKelvin};

use super::air::{ATMOSPHERE, Gas};

/// How a receiver's walls exchange heat with their surroundings.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Walls {
    /// So well that the gas stays at the surroundings' temperature.
    Isothermal,
    /// Not at all: the gas fills and empties adiabatically.
    Insulated,
    /// Through a conductance `U A`.
    Conducting(WattsPerKelvin),
}

/// A rigid receiver of gas at a node.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Receiver {
    terminals: [Node; 1],
    gas: Gas,
    volume: f64,
    walls: Walls,
    /// The walls' surroundings, and the gas a fill brings in.
    around: f64,
    inflow: f64,
    /// Gauge pressure, mass and temperature at the last commit.
    pressure: f64,
    mass: f64,
    temperature: f64,
}

impl Receiver {
    /// `volume` of `gas` at `node` behind `walls`, at rest at the atmosphere and at `around`, which is its walls'
    /// surroundings and the temperature of what fills it.
    #[must_use]
    pub fn new(node: Node, volume: CubicMeters, gas: Gas, walls: Walls, around: Kelvin) -> Self {
        let (v, t) = (volume.value(), around.value());
        let mass = ATMOSPHERE.value() * v / (gas.constant.value() * t);
        Self { terminals: [node], gas, volume: v, walls, around: t, inflow: t, pressure: 0.0, mass, temperature: t }
    }

    /// The same receiver filled with gas at `inflow` (an aftercooler's outlet), its walls' surroundings unchanged.
    #[must_use]
    pub fn filled_at(mut self, inflow: Kelvin) -> Self {
        self.inflow = inflow.value();
        self
    }

    /// The same receiver charged to `pressure` (gauge) at its surroundings' temperature.
    #[must_use]
    pub fn charged(mut self, pressure: Pascals) -> Self {
        self.pressure = pressure.value();
        self.mass = (self.pressure + ATMOSPHERE.value()) * self.volume / (self.gas.constant.value() * self.around);
        self
    }

    /// Its gauge pressure at the last commit.
    #[must_use]
    pub fn pressure(&self) -> Pascals {
        Pascals::new(self.pressure)
    }

    /// The gas it holds.
    #[must_use]
    pub fn mass(&self) -> Kilograms {
        Kilograms::new(self.mass)
    }

    /// The gas's temperature, `p V / (m R)`.
    #[must_use]
    pub fn temperature(&self) -> Option<Kelvin> {
        Kelvin::new(self.temperature)
    }

    /// The mass flow in at gauge pressure `p` over a step of `dt`, and its slope in `p`: the first law with the
    /// source temperature and the walls' heat of the step's start.
    fn flow(&self, p: f64, dt: f64) -> (f64, f64) {
        let rise = (p - self.pressure) / dt;
        let r = self.gas.constant.value();
        if self.walls == Walls::Isothermal {
            let store = self.volume / (r * self.around);
            return (store * rise, store / dt);
        }
        let heat = match self.walls {
            Walls::Conducting(ua) => ua.value() * (self.around - self.temperature),
            Walls::Isothermal | Walls::Insulated => 0.0,
        };
        let energy = self.volume / (self.gas.gamma - 1.0);
        // Filling, the gas crossing in is the supply's; emptying, its own. The two meet at no flow.
        let filling = energy * rise - heat >= 0.0;
        let source = self.gas.specific_heat().value() * if filling { self.inflow } else { self.temperature };
        ((energy * rise - heat) / source, energy / (dt * source))
    }
}

impl Element<f64> for Receiver {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        self.walls != Walls::Isothermal
    }

    fn stores(&self) -> bool {
        true
    }

    fn eval(&self, ctx: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (m, g) = self.flow(at(v, 0), ctx.dt.value());
        shunt(flows, jac, 1, 0, m, g);
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        let p = at(v, 0);
        self.mass += self.flow(p, ctx.dt.value()).0 * ctx.dt.value();
        self.pressure = p;
        self.temperature = if self.walls == Walls::Isothermal || self.mass <= 0.0 {
            self.around
        } else {
            (p + ATMOSPHERE.value()) * self.volume / (self.mass * self.gas.constant.value())
        };
    }
}
