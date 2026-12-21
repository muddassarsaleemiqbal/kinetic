//! A hose's leak: the line's pressure ages and fatigues the hose ([`kn_wear::Hose`]), and the hose's hole opens a real
//! sharp-edged orifice from its line to the atmosphere, so the leak drains the circuit's own oil. A spike is counted
//! once, at its peak, when the line falls back under the impulse gate.

use kn_net_core::{Handle, Network, Node};
use kn_net_fluid::{Fluid, Orifice};
use kn_units::{CubicMetersPerSecond, Kelvin, Pascals, Seconds};
use kn_wear::Hose;
use kn_wear::hose::GATE;

/// A hose on a line, with its leak to the atmosphere.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Leak {
    /// The hose's wear.
    pub hose: Hose,
    orifice: Handle<Orifice>,
    line: Node,
    /// The highest pressure of the spike under way, if the line is above the gate.
    spike: Option<f64>,
}

impl Leak {
    /// Puts a hose on `line`, with its leak orifice, shut while the hose is sound.
    pub fn new(net: &mut Network<f64>, hose: Hose, line: Node, fluid: Fluid) -> Self {
        let orifice = net.add(Orifice::new(line, Node::REFERENCE, hose.leak(), fluid));
        Self { hose, orifice, line, spike: None }
    }

    /// After a network step of `step` with the hose at `temperature`: ages it, counts a finished spike, bursts it
    /// above its residual burst pressure, and sizes the orifice to its hole. Gives whether it burst now.
    pub fn sample(&mut self, net: &mut Network<f64>, step: Seconds, temperature: Kelvin) -> bool {
        let line = net.potential(self.line);
        self.hose.heat(step, temperature);
        if line >= GATE * self.hose.working.value() {
            self.spike = Some(self.spike.map_or(line, |peak| peak.max(line)));
        } else if let Some(peak) = self.spike.take() {
            self.hose.pressure(Pascals::new(peak));
        }
        let burst = self.hose.check(Pascals::new(line));
        if let Some(orifice) = net.get_mut(self.orifice) {
            orifice.set_area(self.hose.leak());
        }
        burst
    }

    /// The oil leaving through the leak at the last step.
    #[must_use]
    pub fn flow(&self, net: &Network<f64>) -> CubicMetersPerSecond {
        net.get(self.orifice).map_or(CubicMetersPerSecond::ZERO, Orifice::flow)
    }
}
