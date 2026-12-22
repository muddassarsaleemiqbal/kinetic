//! A fixed-displacement hydraulic motor on a shaft: it swallows `Q = D ω` plus its leakage, and turns its shaft
//! with `T = η_hm D Δp`, `Δp` its inlet's pressure over its outlet's, while its oil drives the shaft; overrun by its
//! load it pumps against its outlet and takes from its shaft `T = D Δp / η_hm`, as a pump does (Merritt, *Hydraulic
//! Control Systems*, 1967, section 3.10; with `D` per revolution, `T = η_hm D_rev Δp / 2π`). The pump run backwards:
//! the torque is its mechanical port's effort, along the rotation that its inlet's oil drives. Either port may be the
//! inlet, so it turns both ways and brakes an overrunning load. Between motoring and pumping the switch is the pump's,
//! smooth and monotone (`docs/decisions.md`, §119; `shaft.rs`).

use kn_units::{CubicMetersPerRadian, CubicMetersPerSecond, NewtonMeters, Pascals};

use kn_net_core::stamp::{add, at};
use kn_net_core::{Ctx, Element, Node, PortKind};

use crate::shaft::{self, Film};

/// A fixed-displacement motor. Terminals: A (its inlet when turning forward), B.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct HydraulicMotor {
    terminals: [Node; 2],
    displacement: CubicMetersPerRadian,
    /// Leakage across it from A to B, m³/(s·Pa).
    leakage: f64,
    efficiency: f64,
    /// The width of the switch between pumping and motoring in `Δp ω`, Pa·rad/s (`shaft.rs`).
    width: f64,
    #[serde(default)]
    film: Film,
    rate: f64,
    angle: f64,
    flow: CubicMetersPerSecond,
    drop: Pascals,
}

impl HydraulicMotor {
    /// A motor of `displacement`, hydromechanical efficiency `efficiency` (taken between 0.2 and 1) and a leakage
    /// that passes `slip` of its swallowed flow at `rated` pressure and `rated_speed` (rad/s): a volumetric efficiency
    /// of `1 − slip` there.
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
        // Of the flow it swallows, `D ω / (1 − slip)`, not of the `D ω` that turns it.
        let share = kn_math::det::clamp(slip, 0.0, 0.99);
        let leakage = share / (1.0 - share) * displacement.value() * rated_speed / rated.value();
        Self {
            terminals: [a, b],
            displacement,
            leakage,
            efficiency: shaft::efficiency(efficiency),
            width: shaft::width(rated, rated_speed),
            film: Film::new(efficiency, displacement, rated, rated_speed),
            rate: 0.0,
            angle: 0.0,
            flow: CubicMetersPerSecond::ZERO,
            drop: Pascals::ZERO,
        }
    }

    fn leaks(&self) -> f64 {
        self.leakage * self.film.leaks()
    }

    /// The flow from A through it to B at potentials `v`.
    fn swallowed(&self, v: &[f64]) -> f64 {
        self.displacement.value() * self.rate + self.leaks() * (at(v, 0) - at(v, 1))
    }

    /// The torque it gives its shaft along its rotation at pressure drop `drop` (A over B) and its present rate: the
    /// pump's taken torque turned round, its pump running from A to B and raising `−drop`.
    fn given(&self, drop: f64) -> f64 {
        let taken = shaft::taken(self.efficiency, self.width, self.displacement.value(), -drop, self.rate);
        -(taken + self.film.drags(self.rate))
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

    /// The torque it gives its shaft (negative where its load overruns it and it pumps), at the last commit.
    #[must_use]
    pub fn torque(&self) -> NewtonMeters {
        NewtonMeters::new(self.given(self.drop.value()))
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

    fn set_viscosity(&mut self, ratio: f64) {
        self.film.set(ratio);
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let q = self.swallowed(v);
        add(flows, 0, q);
        add(flows, 1, -q);
        let leaks = self.leaks();
        add(jac, 0, leaks);
        add(jac, 1, -leaks);
        add(jac, 2, -leaks);
        add(jac, 3, leaks);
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
        self.given(at(v, 0) - at(v, 1))
    }
}
