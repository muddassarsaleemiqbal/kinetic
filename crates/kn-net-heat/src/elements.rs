//! The heat elements.

use kn_units::{JoulesPerKelvin, JoulesPerKilogramKelvin, Kelvin, KilogramsPerSecond, Watts, WattsPerKelvin};

use kn_net_core::stamp::{add, at, between, shunt};
use kn_net_core::{Branch, Ctx, Element, Node};

/// A body's heat capacity at a node, `C dT/dt`, by backward Euler.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct HeatCapacity {
    terminals: [Node; 1],
    capacity: JoulesPerKelvin,
    previous: f64,
}

impl HeatCapacity {
    /// `capacity` at `node`, starting at `start`.
    #[must_use]
    pub fn new(node: Node, capacity: JoulesPerKelvin, start: Kelvin) -> Self {
        Self { terminals: [node], capacity, previous: start.value() }
    }

    /// Its temperature at the last commit.
    #[must_use]
    pub fn temperature(&self) -> Kelvin {
        Kelvin::new(self.previous).unwrap_or(Kelvin::ABSOLUTE_ZERO)
    }
}

impl Element<f64> for HeatCapacity {
    fn start(&self) -> Option<f64> {
        Some(self.previous)
    }

    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn branches(&self) -> &[Branch] {
        &[Branch::Shunt(0)]
    }

    fn eval(&self, ctx: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let g = self.capacity.value() / ctx.dt.value();
        shunt(flows, jac, 1, 0, g * (at(v, 0) - self.previous), g);
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        self.previous = at(v, 0);
    }
}

/// A thermal conductance between two nodes (conduction `k A / L`, or contact).
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Conductance {
    terminals: [Node; 2],
    g: WattsPerKelvin,
    flow: Watts,
}

impl Conductance {
    /// A conductance `g` between `a` and `b`.
    #[must_use]
    pub fn new(a: Node, b: Node, g: WattsPerKelvin) -> Self {
        Self { terminals: [a, b], g, flow: Watts::ZERO }
    }

    /// Sets its conductance, as the flow over a wetted wall changes it.
    pub fn set(&mut self, g: WattsPerKelvin) {
        self.g = g;
    }

    /// The heat flowing from `a` to `b`.
    #[must_use]
    pub fn flow(&self) -> Watts {
        self.flow
    }
}

impl Element<f64> for Conductance {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn branches(&self) -> &[Branch] {
        &[Branch::Pair(0, 1)]
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let g = self.g.value();
        between(flows, jac, 2, (0, 1), g * (at(v, 0) - at(v, 1)), g);
    }

    // Its commit is a function of its potentials alone (exact latency).
    fn steady(&self) -> bool {
        true
    }
    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        self.flow = Watts::new(self.g.value() * (at(v, 0) - at(v, 1)));
    }
}

/// Heat lost to the surrounding air, `UA (T − T_air)` (Newton's law of cooling; a radiator's `UA`).
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Convection {
    terminals: [Node; 1],
    /// The surface's `h A` or `UA`; a fan or the air's speed changes it.
    pub ua: WattsPerKelvin,
    air: Kelvin,
    flow: Watts,
}

impl Convection {
    /// A surface of `ua` at `node` in air at `air`.
    #[must_use]
    pub fn new(node: Node, ua: WattsPerKelvin, air: Kelvin) -> Self {
        Self { terminals: [node], ua, air, flow: Watts::ZERO }
    }

    /// Sets the air's temperature.
    pub fn set_air(&mut self, air: Kelvin) {
        self.air = air;
    }

    /// The heat it gives the air.
    #[must_use]
    pub fn flow(&self) -> Watts {
        self.flow
    }
}

impl Element<f64> for Convection {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn branches(&self) -> &[Branch] {
        &[Branch::Shunt(0)]
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let g = self.ua.value();
        shunt(flows, jac, 1, 0, g * (at(v, 0) - self.air.value()), g);
    }

    // Its commit is a function of its potentials alone (exact latency).
    fn steady(&self) -> bool {
        true
    }
    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        self.flow = Watts::new(self.ua.value() * (at(v, 0) - self.air.value()));
    }
}

/// Heat put in at a node: a flame, set each step from the element that makes it (a burner's fuel flow).
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct HeatSource {
    terminals: [Node; 1],
    /// The heat it gives.
    pub power: Watts,
}

impl HeatSource {
    /// A source at `node`, giving nothing yet.
    #[must_use]
    pub fn new(node: Node) -> Self {
        Self { terminals: [node], power: Watts::ZERO }
    }
}

impl Element<f64> for HeatSource {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn branches(&self) -> &[Branch] {
        &[Branch::Shunt(0)]
    }

    fn eval(&self, _: &Ctx, _: &[f64], flows: &mut [f64], _: &mut [f64]) {
        add(flows, 0, -self.power.value());
    }
}

/// Heat carried by a flowing liquid from one node to the next: `ṁ c_p T` of the upstream node (the upwind
/// scheme, which keeps temperatures bounded; Patankar, *Numerical Heat Transfer and Fluid Flow*, section 5.2).
/// The mass flow is set each step from the fluid network's own flow through that path.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Transport {
    terminals: [Node; 2],
    /// The mass flow from the first node to the second (negative: the other way).
    pub mass_flow: KilogramsPerSecond,
    specific_heat: JoulesPerKilogramKelvin,
}

impl Transport {
    /// A path from `from` to `to` for a liquid of `specific_heat`.
    #[must_use]
    pub fn new(from: Node, to: Node, specific_heat: JoulesPerKilogramKelvin) -> Self {
        Self { terminals: [from, to], mass_flow: KilogramsPerSecond::ZERO, specific_heat }
    }
}

impl Element<f64> for Transport {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let c = self.mass_flow.value() * self.specific_heat.value();
        // Upwind: the heat leaving the upstream node is c·T_upstream, arriving at the other.
        let (up, down) = if c >= 0.0 { (0, 1) } else { (1, 0) };
        let c = c.abs();
        add(flows, up, c * at(v, up));
        add(flows, down, -c * at(v, up));
        add(jac, up * 2 + up, c);
        add(jac, down * 2 + up, -c);
    }
}
