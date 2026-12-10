//! A fixed-displacement pump on a shaft: it delivers `Q = D ω` less its leakage, and loads its shaft with
//! `T = D Δp / η_hm` (Merritt, *Hydraulic Control Systems*, section 3.10; with `D` per radian,
//! `T = D_rev Δp / (2π η_hm)`). The torque is its mechanical port's effort, against the rotation.

use kn_units::{CubicMetersPerRadian, CubicMetersPerSecond, NewtonMeters, Pascals};

use kn_net_core::stamp::{add, at};
use kn_net_core::{Ctx, Element, Node, PortKind};

/// A fixed-displacement pump. Terminals: inlet, outlet.
#[derive(Clone, Debug)]
pub struct Pump {
    terminals: [Node; 2],
    displacement: CubicMetersPerRadian,
    /// Leakage from outlet to inlet, m³/(s·Pa).
    leakage: f64,
    efficiency: f64,
    rate: f64,
    angle: f64,
    flow: CubicMetersPerSecond,
    rise: Pascals,
}

impl Pump {
    /// A pump of `displacement`, hydromechanical efficiency `efficiency` and a leakage that loses `slip` of its
    /// delivery at `rated` pressure and `rated_speed` (rad/s) — a volumetric efficiency of `1 − slip` there.
    #[must_use]
    pub fn new(
        inlet: Node,
        outlet: Node,
        displacement: CubicMetersPerRadian,
        efficiency: f64,
        slip: f64,
        rated: Pascals,
        rated_speed: f64,
    ) -> Self {
        let leakage = slip * displacement.value() * rated_speed / rated.value();
        Self {
            terminals: [inlet, outlet],
            displacement,
            leakage,
            efficiency,
            rate: 0.0,
            angle: 0.0,
            flow: CubicMetersPerSecond::ZERO,
            rise: Pascals::ZERO,
        }
    }

    fn delivery(&self, v: &[f64]) -> f64 {
        self.displacement.value() * self.rate - self.leakage * (at(v, 1) - at(v, 0))
    }

    /// Its delivery, inlet to outlet.
    #[must_use]
    pub fn flow(&self) -> CubicMetersPerSecond {
        self.flow
    }

    /// The pressure it raises, outlet minus inlet.
    #[must_use]
    pub fn rise(&self) -> Pascals {
        self.rise
    }

    /// The torque it takes from its shaft.
    #[must_use]
    pub fn torque(&self) -> NewtonMeters {
        self.displacement * self.rise / self.efficiency
    }

    /// Its shaft angle (the multibody solver's), for drawing its rotor.
    #[must_use]
    pub fn angle(&self) -> f64 {
        self.angle
    }
}

impl Element<f64> for Pump {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let q = self.delivery(v);
        add(flows, 0, q);
        add(flows, 1, -q);
        // ∂q/∂p_in = +leak, ∂q/∂p_out = −leak.
        add(jac, 0, self.leakage);
        add(jac, 1, -self.leakage);
        add(jac, 2, -self.leakage);
        add(jac, 3, self.leakage);
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        self.flow = CubicMetersPerSecond::new(self.delivery(v));
        self.rise = Pascals::new(at(v, 1) - at(v, 0));
    }

    fn port(&self) -> Option<PortKind> {
        Some(PortKind::Rotary)
    }

    fn set_motion(&mut self, rate: f64, position: f64) {
        self.rate = rate;
        self.angle = position;
    }

    fn motion(&self) -> (f64, f64) {
        (self.rate, self.angle)
    }

    fn effort(&self, _: &Ctx, v: &[f64]) -> f64 {
        -self.displacement.value() * (at(v, 1) - at(v, 0)) / self.efficiency
    }
}
