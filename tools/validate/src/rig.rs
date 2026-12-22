//! What the cases build with beside the engine's own elements: a stiff voltage and a current source, and the ways they
//! step and read a network without a panic.

use kn_net_core::stamp::{add, at, between};
use kn_net_core::{Branch, Ctx, Domain, Element, Handle, Network, Node, Scalar};
use kn_units::{Kelvin, Seconds};

/// The resistance a stiff electrical source stands behind, Ω: every real part's is thousands of times it.
const STIFF: f64 = 1e-6;

/// The resistance a pressure stands behind, Pa·s/m³: 600 Pa at 36 L/min.
const STIFF_LINE: f64 = 1e6;

/// The resistance a held air pressure stands behind, Pa·s/kg: 40 Pa at the air a small cylinder takes.
const STIFF_AIR: f64 = 1e4;

/// The resistance a held temperature stands behind, K/W.
const STIFF_BODY: f64 = 1e-8;

/// A potential held behind a small resistance: a bench supply, or a pressure kept whatever flows. Terminals: +, −.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub(crate) struct Emf {
    terminals: [Node; 2],
    volts: f64,
    resistance: f64,
}

impl Emf {
    /// `volts` from `minus` to `plus`.
    pub(crate) fn new(plus: Node, minus: Node, volts: f64) -> Self {
        Self { terminals: [plus, minus], volts, resistance: STIFF }
    }

    /// A temperature held at `node` whatever heat flows, a hundredth of a kelvin off at a megawatt.
    pub(crate) fn temperature(node: Node, at: Kelvin) -> Self {
        Self { resistance: STIFF_BODY, ..Self::new(node, Node::REFERENCE, at.value()) }
    }

    /// A gauge pressure of `pascals` at `node`.
    pub(crate) fn pressure(node: Node, pascals: f64) -> Self {
        Self { resistance: STIFF_LINE, ..Self::new(node, Node::REFERENCE, pascals) }
    }

    /// A gauge pressure of `pascals` at a compressed air `node`.
    pub(crate) fn air(node: Node, pascals: f64) -> Self {
        Self { resistance: STIFF_AIR, ..Self::new(node, Node::REFERENCE, pascals) }
    }

    /// Takes it off its node: nothing flows through it from now on.
    pub(crate) fn let_go(&mut self) {
        self.resistance = f64::INFINITY;
    }
}

impl Element<f64> for Emf {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn branches(&self) -> &[Branch] {
        &[Branch::Pair(0, 1)]
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let g = 1.0 / self.resistance;
        between(flows, jac, 2, (0, 1), g * (at(v, 0) - at(v, 1) - self.volts), g);
    }
}

/// A constant flow. Terminals: out of the first, back into the second.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub(crate) struct Current {
    terminals: [Node; 2],
    amps: f64,
}

impl Current {
    pub(crate) fn new(out: Node, back: Node, amps: f64) -> Self {
        Self { terminals: [out, back], amps }
    }
}

impl Element<f64> for Current {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn eval(&self, _: &Ctx, _: &[f64], flows: &mut [f64], _: &mut [f64]) {
        add(flows, 0, -self.amps);
        add(flows, 1, self.amps);
    }
}

/// New electrical nodes.
pub(crate) fn electric<S: Scalar, const N: usize>(net: &mut Network<S>) -> [Node; N] {
    nodes(net, Domain::Electric)
}

/// New nodes of `domain`.
pub(crate) fn nodes<S: Scalar, const N: usize>(net: &mut Network<S>, domain: Domain) -> [Node; N] {
    core::array::from_fn(|_| net.node(domain))
}

/// One step of `dt` seconds, which must converge.
pub(crate) fn step<S: Scalar>(net: &mut Network<S>, dt: f64) -> Result<(), String> {
    let report = net.step(Seconds::new(dt)).map_err(|e| format!("a step failed: {e:?}"))?;
    if report.converged { Ok(()) } else { Err(format!("a step did not converge: {report:?}")) }
}

/// Steps of `dt` seconds for `seconds`, to the nearest step.
pub(crate) fn run<S: Scalar>(net: &mut Network<S>, dt: f64, seconds: f64) -> Result<(), String> {
    let mut left = libm::round(seconds / dt);
    while left > 0.0 {
        step(net, dt)?;
        left -= 1.0;
    }
    Ok(())
}

/// The element `handle` names.
pub(crate) fn read<S: Scalar, T: Element<S>>(net: &Network<S>, handle: Handle<T>) -> Result<&T, String> {
    net.get(handle).ok_or_else(|| "the network lost one of its elements".to_owned())
}

/// The element `handle` names, to change.
pub(crate) fn change<S: Scalar, T: Element<S>>(net: &mut Network<S>, handle: Handle<T>) -> Result<&mut T, String> {
    net.get_mut(handle).ok_or_else(|| "the network lost one of its elements".to_owned())
}

/// `celsius` as a temperature.
pub(crate) fn celsius(celsius: f64) -> Result<Kelvin, String> {
    Kelvin::new(celsius + 273.15).ok_or_else(|| format!("{celsius} °C is no temperature"))
}
