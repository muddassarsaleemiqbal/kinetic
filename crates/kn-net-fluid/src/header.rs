//! A closed circuit's expansion tank: the gas that shares a room of fixed size with the circuit's liquid, at the node where
//! the tank joins it. The gas keeps its temperature, so its pressure goes as how much there is over the room the liquid
//! leaves it,
//!
//! `p + p₀ = p₀ G / (V − L)`,
//!
//! with `G` the gas as the volume it fills at one atmosphere `p₀`, and `V` and `L` the room and the liquid in the whole
//! circuit with its tank. Its liquid is its state, so a step neither makes nor loses any. What puts gas in or lets it out (a
//! cap, boiling, a leak) is the caller's, between steps.

use kn_units::{CubicMeters, Pascals};

use kn_net_core::stamp::{at, shunt};
use kn_net_core::{Ctx, Element, Node};

/// A standard atmosphere, Pa (ISO 2533): gauge zero.
const ATMOSPHERE: f64 = 101_325.0;
/// The least the gas may stand at, Pa absolute.
const LEAST: f64 = 1e3;

/// An expansion tank with the circuit it serves.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Header {
    terminals: [Node; 1],
    room: f64,
    liquid: f64,
    gas: f64,
}

impl Header {
    /// A circuit and tank with `room` in all, holding `liquid`, the rest air at one atmosphere, joined at `node`.
    #[must_use]
    pub fn new(node: Node, room: CubicMeters, liquid: CubicMeters) -> Self {
        let (room, liquid) = (room.value(), liquid.value().min(0.999 * room.value()));
        Self { terminals: [node], room, liquid, gas: room - liquid }
    }

    /// The liquid in the circuit and its tank.
    #[must_use]
    pub fn liquid(&self) -> CubicMeters {
        CubicMeters::new(self.liquid)
    }

    /// The gas, as the volume it fills at one atmosphere.
    #[must_use]
    pub fn gas(&self) -> CubicMeters {
        CubicMeters::new(self.gas)
    }

    /// The room the liquid leaves.
    #[must_use]
    pub fn space(&self) -> CubicMeters {
        CubicMeters::new(self.room - self.liquid)
    }

    /// The gas's pressure over the atmosphere's.
    #[must_use]
    pub fn pressure(&self) -> Pascals {
        Pascals::new(ATMOSPHERE * (self.gas / (self.room - self.liquid).max(1e-9) - 1.0))
    }

    /// Sets the gas in it, as the volume it fills at one atmosphere.
    pub fn set_gas(&mut self, gas: CubicMeters) {
        self.gas = gas.value().max(1e-9);
    }

    /// Changes the liquid by `volume`: swollen by heat, spilt, boiled away or topped up.
    pub fn change(&mut self, volume: CubicMeters) {
        self.liquid = (self.liquid + volume.value()).clamp(0.0, 0.9999 * self.room);
    }

    /// The liquid at gauge pressure `p`, and its slope.
    fn held(&self, p: f64) -> (f64, f64) {
        let absolute = p + ATMOSPHERE;
        if absolute < LEAST {
            // Straight on from the least, so that Newton's method always has a slope to follow.
            let slope = self.gas * ATMOSPHERE / (LEAST * LEAST);
            return (self.room - self.gas * ATMOSPHERE / LEAST + slope * (absolute - LEAST), slope);
        }
        let space = self.gas * ATMOSPHERE / absolute;
        (self.room - space, space / absolute)
    }
}

impl Element<f64> for Header {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, ctx: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (now, slope) = self.held(at(v, 0));
        let dt = ctx.dt.value();
        shunt(flows, jac, 1, 0, (now - self.liquid) / dt, slope / dt);
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        self.liquid = self.held(at(v, 0)).0.clamp(0.0, 0.9999 * self.room);
    }

    fn commit_linear(&mut self, _: &Ctx, from: &[f64], v: &[f64]) {
        let (held, slope) = self.held(at(from, 0));
        self.liquid = (held + slope * (at(v, 0) - at(from, 0))).clamp(0.0, 0.9999 * self.room);
    }
}
