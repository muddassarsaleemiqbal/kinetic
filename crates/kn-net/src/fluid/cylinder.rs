//! A double-acting cylinder: each chamber's oil is compressed as the piston moves and flow enters
//! (`(V/β) dp/dt = Q − A v`, with cavitation below zero gauge), and the chambers' pressures push the rod, `F = p_A A_A − p_B A_B` (Merritt,
//! *Hydraulic Control Systems*, section 6.2). The rod is a mechanical port on a slider joint: its velocity comes
//! from the multibody solver and its force goes back. Seal friction is the joint's.

use kn_units::{Meters, Newtons, Pascals};

use super::Fluid;
use super::compress::stored;
use crate::stamp::{at, shunt};
use crate::{Ctx, Element, Node, PortKind};

/// A double-acting cylinder. Terminals: the cap end (A, extends) and the rod end (B).
#[derive(Clone, Debug)]
pub struct Cylinder {
    terminals: [Node; 2],
    cap_area: f64,
    rod_area: f64,
    stroke: f64,
    dead: f64,
    bulk: f64,
    rate: f64,
    travel: f64,
    previous: [f64; 2],
    force: Newtons,
}

impl Cylinder {
    /// A cylinder of `bore`, `rod` diameter and `stroke`, with `fluid`, each chamber holding a dead volume of 5 %
    /// of its swept volume plus its port.
    #[must_use]
    pub fn new(cap: Node, rod_end: Node, bore: Meters, rod: Meters, stroke: Meters, fluid: Fluid) -> Self {
        let cap_area = core::f64::consts::PI * bore.value() * bore.value() / 4.0;
        let rod_area = cap_area - core::f64::consts::PI * rod.value() * rod.value() / 4.0;
        Self {
            terminals: [cap, rod_end],
            cap_area,
            rod_area,
            stroke: stroke.value(),
            dead: 0.05 * cap_area * stroke.value() + 2e-5,
            bulk: fluid.bulk_modulus.value(),
            rate: 0.0,
            travel: 0.0,
            previous: [0.0; 2],
            force: Newtons::ZERO,
        }
    }

    /// The chambers' volumes now.
    fn volumes(&self) -> [f64; 2] {
        let x = kn_math::det::max(kn_math::det::min(self.travel, self.stroke), 0.0);
        [self.dead + self.cap_area * x, self.dead + self.rod_area * (self.stroke - x)]
    }

    /// The force on the rod at the last commit, extending positive.
    #[must_use]
    pub fn force(&self) -> Newtons {
        self.force
    }

    /// The cap end's and rod end's pressures at the last commit.
    #[must_use]
    pub fn pressures(&self) -> [Pascals; 2] {
        self.previous.map(Pascals::new)
    }

    /// The rod's travel (the multibody solver's).
    #[must_use]
    pub fn travel(&self) -> Meters {
        Meters::new(self.travel)
    }

    /// The cap end's area.
    #[must_use]
    pub fn cap_area(&self) -> kn_units::SquareMeters {
        kn_units::SquareMeters::new(self.cap_area)
    }
}

impl Element<f64> for Cylinder {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, ctx: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let dt = ctx.dt.value();
        let volumes = self.volumes();
        let moving = [self.cap_area * self.rate, -self.rod_area * self.rate];
        for (k, ((&vol, &before), &q)) in volumes.iter().zip(&self.previous).zip(&moving).enumerate() {
            let cap = vol / self.bulk;
            let (now, slope) = stored(at(v, k), cap);
            shunt(flows, jac, 2, k, (now - stored(before, cap).0) / dt + q, slope / dt);
        }
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        self.previous = [at(v, 0), at(v, 1)];
        self.force = Newtons::new(at(v, 0) * self.cap_area - at(v, 1) * self.rod_area);
    }

    fn port(&self) -> Option<PortKind> {
        Some(PortKind::Linear)
    }

    fn set_motion(&mut self, rate: f64, position: f64) {
        self.rate = rate;
        self.travel = position;
    }

    fn motion(&self) -> (f64, f64) {
        (self.rate, self.travel)
    }

    fn effort(&self, _: &Ctx, v: &[f64]) -> f64 {
        at(v, 0) * self.cap_area - at(v, 1) * self.rod_area
    }
}
