//! A volume of liquid at a node: its compressibility stores flow, `Q = (V/β) dp/dt` (Merritt, section 2.3),
//! with cavitation below zero gauge (`compress`), integrated by backward Euler. Every hose's and chamber's volume
//! belongs at a node as one of these.
//!
//! A boiling liquid holds a vapour pocket: a volume that stands while the pressure is below the vapour's saturation
//! pressure and condenses as the pressure is pushed past it, so liquid pushed in fills the pocket at about that
//! pressure before any pressure builds (a vapour lock). The pocket condenses over a 1 kPa logistic band about the
//! saturation pressure, smooth for Newton's method.

use kn_units::{CubicMeters, Pascals};

use super::Fluid;
use super::compress::{squeezed, stored};
use kn_net_core::stamp::{at, shunt};
use kn_net_core::{Ctx, Element, Node};

/// A compressible volume at a node.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Volume {
    terminals: [Node; 1],
    capacitance: f64,
    previous: f64,
    /// The volume stored at `previous`: fixed through a step, so found once at its commit, not at every stamp.
    stored_before: f64,
    /// The vapour pocket, m³, and the gauge pressure it condenses at, Pa.
    #[serde(default)]
    vapour: f64,
    #[serde(default)]
    saturation: f64,
    /// The volume, and the bubbles in it, m³ at the atmosphere's pressure.
    volume: f64,
    #[serde(default)]
    air: f64,
}

/// The pressure band over which a vapour pocket condenses, Pa.
const CONDENSE: f64 = 1000.0;

impl Volume {
    /// `volume` of `fluid` at `node`, starting at zero gauge pressure.
    #[must_use]
    pub fn new(node: Node, volume: CubicMeters, fluid: Fluid) -> Self {
        let capacitance = volume.value() / fluid.bulk_modulus.value();
        let stored_before = stored(0.0, capacitance).0;
        let (volume, air) = (volume.value(), 0.0);
        Self { terminals: [node], capacitance, previous: 0.0, stored_before, vapour: 0.0, saturation: 0.0, volume, air }
    }

    /// Sets the vapour pocket a boiling liquid holds here and the gauge pressure it condenses at; zero clears it.
    /// Liquid the pocket pushes out leaves the node from the next step.
    pub fn set_vapour(&mut self, vapour: CubicMeters, saturation: Pascals) {
        self.vapour = vapour.value().max(0.0);
        self.saturation = saturation.value();
    }

    /// Sets the share of its liquid that is bubbles of air, taken at the atmosphere's pressure ([`AirInOil`](crate::AirInOil)). They come
    /// and go with the liquid that carries them, so its pressure stays.
    pub fn set_air(&mut self, share: f64) {
        self.air = self.volume * kn_math::det::clamp(share, 0.0, 1.0);
        self.stored_before = self.held(self.previous).0;
    }

    /// The vapour pocket.
    #[must_use]
    pub fn vapour(&self) -> CubicMeters {
        CubicMeters::new(self.vapour)
    }

    /// The liquid stored at gauge pressure `p` beyond its volume at zero gauge, the vapour pocket taking up room
    /// below its saturation pressure, and its derivative.
    fn held(&self, p: f64) -> (f64, f64) {
        let (liquid, slope) = stored(p, self.capacitance);
        let (room, more) = squeezed(p, self.air);
        let (liquid, slope) = (liquid + room, slope + more);
        if self.vapour <= 0.0 {
            return (liquid, slope);
        }
        let z = kn_math::det::clamp((p - self.saturation) / CONDENSE, -60.0, 60.0);
        let standing = 1.0 / (1.0 + libm::exp(z));
        (liquid - self.vapour * standing, slope + self.vapour * standing * (1.0 - standing) / CONDENSE)
    }

    /// The liquid its compressibility holds at the last commit, beyond its volume at zero gauge.
    #[must_use]
    pub fn squeezed(&self) -> CubicMeters {
        CubicMeters::new(self.stored_before)
    }

    /// Its pressure at the last commit.
    #[must_use]
    pub fn pressure(&self) -> Pascals {
        Pascals::new(self.previous)
    }
}

impl Element<f64> for Volume {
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
        let (now, slope) = self.held(at(v, 0));
        let dt = ctx.dt.value();
        shunt(flows, jac, 1, 0, (now - self.stored_before) / dt, slope / dt);
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        self.previous = at(v, 0);
        self.stored_before = self.held(self.previous).0;
    }

    fn commit_linear(&mut self, _: &Ctx, from: &[f64], v: &[f64]) {
        let (p0, p1) = (at(from, 0), at(v, 0));
        let (held, slope) = self.held(p0);
        self.stored_before = held + slope * (p1 - p0);
        self.previous = p1;
    }
}
