//! A semiconductor diode by Shockley's law, `I = I_s (e^{V / n V_T} − 1)` (Sedra & Smith, *Microelectronic
//! Circuits*, 7th ed., section 4.2), with `V_T = k T / q` at 300 K. Past a forward current of 10 kA its law goes on
//! along its tangent, so Newton's method can never ask the exponential for a value it cannot hold (the limiting of
//! Nagel, *SPICE2*, UCB/ERL M520, 1975, section 4.4, done in the element).

use kn_units::{Amps, Volts};

use kn_net_core::stamp::{at, between};
use kn_net_core::{Ctx, Element, Node};

/// The thermal voltage at 300 K, `k T / q`, V (CODATA 2018 constants).
const THERMAL: f64 = 1.380_649e-23 * 300.0 / 1.602_176_634e-19;
/// The forward current past which the law is continued along its tangent, A.
const LINEAR_ABOVE: f64 = 1e4;

/// A diode. Terminals: anode, cathode.
#[derive(Clone, Debug)]
pub struct Diode {
    terminals: [Node; 2],
    saturation: f64,
    /// `n V_T`, V.
    slope_voltage: f64,
    /// Where the law turns to its tangent, V.
    knee: f64,
    current: Amps,
    voltage: Volts,
}

impl Diode {
    /// A diode with saturation current `saturation` and ideality factor `ideality`.
    #[must_use]
    pub fn new(anode: Node, cathode: Node, saturation: Amps, ideality: f64) -> Self {
        let slope_voltage = ideality * THERMAL;
        let is = saturation.value();
        let knee = slope_voltage * libm::log(LINEAR_ABOVE / is + 1.0);
        Self {
            terminals: [anode, cathode],
            saturation: is,
            slope_voltage,
            knee,
            current: Amps::ZERO,
            voltage: Volts::ZERO,
        }
    }

    /// A 1 A silicon rectifier: `I_s` = 1 nA, `n` = 1.5, about 0.80 V forward at 1 A (the 0.8–1.1 V that 1 A
    /// silicon rectifiers' data sheets give).
    #[must_use]
    pub fn rectifier(anode: Node, cathode: Node) -> Self {
        Self::new(anode, cathode, Amps::new(1e-9), 1.5)
    }

    fn law(&self, v: f64) -> (f64, f64) {
        if v > self.knee {
            let e = libm::exp(self.knee / self.slope_voltage);
            let g = self.saturation * e / self.slope_voltage;
            (self.saturation * (e - 1.0) + g * (v - self.knee), g)
        } else {
            let e = libm::exp(v / self.slope_voltage);
            (self.saturation * (e - 1.0), self.saturation * e / self.slope_voltage)
        }
    }

    /// The current, anode to cathode, at the last commit.
    #[must_use]
    pub fn current(&self) -> Amps {
        self.current
    }

    /// The voltage across it, anode over cathode, at the last commit.
    #[must_use]
    pub fn voltage(&self) -> Volts {
        self.voltage
    }
}

impl Element<f64> for Diode {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        // A conductance of 1e-12 S across it, as every real junction leaks, keeps a reversed diode's node solvable.
        let d = at(v, 0) - at(v, 1);
        let (i, g) = self.law(d);
        between(flows, jac, 2, (0, 1), i + 1e-12 * d, g + 1e-12);
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        let d = at(v, 0) - at(v, 1);
        self.voltage = Volts::new(d);
        self.current = Amps::new(self.law(d).0 + 1e-12 * d);
    }
}
