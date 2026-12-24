//! The heat elements.

use kn_units::{
    JoulesPerKelvin, JoulesPerKilogramKelvin, Kelvin, KilogramsPerSecond, SquareMeters, Watts, WattsPerKelvin,
    WattsPerSquareMeter,
};

use kn_net_core::stamp::{add, at, conductance, line, shunt, whole};
use kn_net_core::{Branch, Ctx, Element, Line, Node};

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
        whole(self, ctx, v, flows, jac);
    }

    fn lines(&self, ctx: &Ctx, v: &[f64], lines: &mut [Line<f64>; 2]) -> bool {
        let g = self.capacity.value() / ctx.dt.value();
        lines[0] = line(g * (at(v, 0) - self.previous), g);
        true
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

    fn eval(&self, ctx: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        whole(self, ctx, v, flows, jac);
    }

    fn lines(&self, _: &Ctx, v: &[f64], lines: &mut [Line<f64>; 2]) -> bool {
        lines[0] = conductance(v, (0, 1), self.g.value());
        true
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

    fn eval(&self, ctx: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        whole(self, ctx, v, flows, jac);
    }

    fn lines(&self, _: &Ctx, v: &[f64], lines: &mut [Line<f64>; 2]) -> bool {
        let g = self.ua.value();
        lines[0] = line(g * (at(v, 0) - self.air.value()), g);
        true
    }

    // Its commit is a function of its potentials alone (exact latency).
    fn steady(&self) -> bool {
        true
    }
    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        self.flow = Watts::new(self.ua.value() * (at(v, 0) - self.air.value()));
    }
}

/// The Stefan–Boltzmann constant, W/(m²·K⁴) (CODATA 2018).
const STEFAN: f64 = 5.670_374_419e-8;

/// What stands around a surface out of doors.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Sky {
    /// The air's temperature.
    pub air: Kelvin,
    /// How freely it gives its heat to that air, `h A`.
    pub ua: WattsPerKelvin,
    /// The sunlight it takes in.
    pub sunlight: Watts,
    /// The longwave radiation down onto it from the sky and the ground it sees.
    pub longwave: WattsPerSquareMeter,
}

/// A surface out of doors, painted steel or glass or bare ground: it takes in sunlight and the sky's longwave, glows by its own temperature,
/// `ε σ A T⁴`, and gives its heat to the wind (Incropera & DeWitt §1.3; Oke, *Boundary Layer Climates*, 1987, ch. 1). In the sun it runs hot, and under a
/// clear night colder than the air.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Outside {
    terminals: [Node; 1],
    area: SquareMeters,
    emissivity: f64,
    sky: Sky,
    flow: Watts,
}

impl Outside {
    /// `area` of surface of `emissivity` at `node`, under `sky`.
    #[must_use]
    pub fn new(node: Node, area: SquareMeters, emissivity: f64, sky: Sky) -> Self {
        Self { terminals: [node], area, emissivity, sky, flow: Watts::ZERO }
    }

    /// Its area.
    #[must_use]
    pub const fn area(&self) -> SquareMeters {
        self.area
    }

    /// Sets what stands around it.
    pub fn set(&mut self, sky: Sky) {
        self.sky = sky;
    }

    /// The heat it loses to the sky and the air, less what it takes in.
    #[must_use]
    pub fn flow(&self) -> Watts {
        self.flow
    }

    /// What it loses at `t` kelvin, W, and how much more for each kelvin.
    fn loses(&self, t: f64) -> (f64, f64) {
        let (Sky { air, ua, sunlight, longwave }, glows) = (self.sky, self.emissivity * self.area.value());
        let radiated = glows * (STEFAN * t * t * t * t - longwave.value());
        (
            radiated + ua.value() * (t - air.value()) - sunlight.value(),
            ua.value() + 4.0 * glows * STEFAN * t * t * t.abs(),
        )
    }
}

impl Element<f64> for Outside {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn branches(&self) -> &[Branch] {
        &[Branch::Shunt(0)]
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (q, g) = self.loses(at(v, 0));
        shunt(flows, jac, 1, 0, q, g);
    }

    fn nonlinear(&self) -> bool {
        true
    }

    // Its commit is a function of its potential alone (exact latency).
    fn steady(&self) -> bool {
        true
    }
    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        self.flow = Watts::new(self.loses(at(v, 0)).0);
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
