//! A fixed-displacement hydraulic motor on a shaft: it swallows `Q = D ω` plus its leakage, and turns its shaft
//! with `T = η_hm D Δp`, `Δp` its inlet's pressure over its outlet's (Merritt, *Hydraulic Control Systems*,
//! section 3.10; with `D` per revolution, `T = η_hm D_rev Δp / 2π`). The pump run backwards: the torque is its
//! mechanical port's effort, along the rotation that its inlet's oil drives. Either port may be the inlet, so it
//! turns both ways and brakes an overrunning load (it then pumps against its outlet).

use kn_units::{CubicMetersPerRadian, CubicMetersPerSecond, NewtonMeters, Pascals};

use kn_net_core::stamp::{add, at};
use kn_net_core::{Ctx, Element, Node, PortKind};

/// A fixed-displacement motor. Terminals: A (its inlet when turning forward), B.
#[derive(Clone, Debug)]
pub struct HydraulicMotor {
    terminals: [Node; 2],
    displacement: CubicMetersPerRadian,
    /// Leakage across it from A to B, m³/(s·Pa).
    leakage: f64,
    efficiency: f64,
    rate: f64,
    angle: f64,
    flow: CubicMetersPerSecond,
    drop: Pascals,
}

impl HydraulicMotor {
    /// A motor of `displacement`, hydromechanical efficiency `efficiency` and a leakage that passes `slip` of its
    /// swallowed flow at `rated` pressure and `rated_speed` (rad/s): a volumetric efficiency of `1 − slip` there.
    #[must_use]
    pub fn new(
        a: Node,
        b: Node,
        displacement: CubicMetersPerRadian,
        efficiency: f64,
        slip: f64,
        rated: Pascals,
        rated_speed: f64,
    ) -> Self {
        let leakage = slip * displacement.value() * rated_speed / rated.value();
        Self {
            terminals: [a, b],
            displacement,
            leakage,
            efficiency,
            rate: 0.0,
            angle: 0.0,
            flow: CubicMetersPerSecond::ZERO,
            drop: Pascals::ZERO,
        }
    }

    /// The flow from A through it to B at potentials `v`.
    fn swallowed(&self, v: &[f64]) -> f64 {
        self.displacement.value() * self.rate + self.leakage * (at(v, 0) - at(v, 1))
    }

    /// The flow through it, A to B, at the last commit.
    #[must_use]
    pub fn flow(&self) -> CubicMetersPerSecond {
        self.flow
    }

    /// The pressure across it, A over B, at the last commit.
    #[must_use]
    pub fn drop(&self) -> Pascals {
        self.drop
    }

    /// The torque it gives its shaft at the last commit.
    #[must_use]
    pub fn torque(&self) -> NewtonMeters {
        self.displacement * self.drop * self.efficiency
    }

    /// Its shaft angle (the multibody solver's).
    #[must_use]
    pub fn angle(&self) -> f64 {
        self.angle
    }
}

impl Element<f64> for HydraulicMotor {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let q = self.swallowed(v);
        add(flows, 0, q);
        add(flows, 1, -q);
        add(jac, 0, self.leakage);
        add(jac, 1, -self.leakage);
        add(jac, 2, -self.leakage);
        add(jac, 3, self.leakage);
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        self.flow = CubicMetersPerSecond::new(self.swallowed(v));
        self.drop = Pascals::new(at(v, 0) - at(v, 1));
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
        self.efficiency * self.displacement.value() * (at(v, 0) - at(v, 1))
    }
}
