//! A permanent-magnet DC motor: back-EMF `k ω`, armature resistance `R` and inductance `L`, torque `k i` on a shaft.
//!
//! The armature obeys `V = R i + L di/dt + k ω` and gives `τ = k i` (Hughes & Drury, *Electric Motors and Drives*,
//! 5th ed., sections 3.2 to 3.4): at stall it gives `k V / R`, unloaded it runs at `V / k`. The inductance is
//! integrated by backward Euler. Its shaft is a mechanical port: the speed comes from the multibody solver and the
//! torque goes back to it, falling by `k² / (R + L/Δt)` per rad/s within the step.

use kn_units::{Amps, Henries, NewtonMeters, Ohms, RadiansPerSecond, VoltSecondsPerRadian, Volts};

use kn_net_core::stamp::{at, line, whole};
use kn_net_core::{Branch, Ctx, Element, Line, Node, PortKind};

/// A DC motor.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct DcMotor {
    terminals: [Node; 2],
    k: VoltSecondsPerRadian,
    resistance: Ohms,
    inductance: Henries,
    rate: f64,
    angle: f64,
    current: Amps,
}

impl DcMotor {
    /// A motor between its positive and negative terminals.
    #[must_use]
    pub fn new(positive: Node, negative: Node, k: VoltSecondsPerRadian, resistance: Ohms, inductance: Henries) -> Self {
        Self { terminals: [positive, negative], k, resistance, inductance, rate: 0.0, angle: 0.0, current: Amps::ZERO }
    }

    fn branch(&self, ctx: &Ctx, volts: f64) -> (f64, f64) {
        let l_dt = self.inductance.value() / ctx.dt.value();
        let g = 1.0 / (self.resistance.value() + l_dt);
        let i = g * (volts - self.k.value() * self.rate + l_dt * self.current.value());
        (i, g)
    }

    /// The armature current.
    #[must_use]
    pub fn current(&self) -> Amps {
        self.current
    }

    /// The torque on its shaft.
    #[must_use]
    pub fn torque(&self) -> NewtonMeters {
        self.k * self.current
    }

    /// Its back-EMF.
    #[must_use]
    pub fn back_emf(&self) -> Volts {
        self.k * RadiansPerSecond::new(self.rate)
    }

    /// Its shaft speed.
    #[must_use]
    pub fn speed(&self) -> RadiansPerSecond {
        RadiansPerSecond::new(self.rate)
    }
}

impl Element<f64> for DcMotor {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn branches(&self) -> &[Branch] {
        &[Branch::Pair(0, 1)]
    }

    fn eval(&self, ctx: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        whole(self, ctx, v, flows, jac);
    }

    fn lines(&self, ctx: &Ctx, v: &[f64], lines: &mut [Line<f64>; 2]) -> bool {
        let (i, g) = self.branch(ctx, at(v, 0) - at(v, 1));
        lines[0] = line(i, g);
        true
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        self.current = Amps::new(self.branch(ctx, at(v, 0) - at(v, 1)).0);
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

    fn effort(&self, ctx: &Ctx, v: &[f64]) -> f64 {
        self.k.value() * self.branch(ctx, at(v, 0) - at(v, 1)).0
    }
}
