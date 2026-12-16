//! A synchronous generator: an EMF behind its sub-transient impedance in each phase, star-connected.
//!
//! The EMF is proportional to shaft speed at constant excitation (`E = λ ω`) and the reactance to frequency; the
//! sub-transient reactance `X″d` sets the initial short-circuit current (IEC 60909-0, section 6.6; Kundur, *Power
//! System Stability and Control*, section 5.1). Its stator resistance follows IEC 60909-0 when not given:
//! `R = 0.15 X″d` for sets under 1 kV. The electrical torque on its shaft is `Σ Re(λ_k I_k*)` against the
//! rotation: the air-gap power over the shaft's speed. Its decrement from sub-transient to synchronous reactance
//! is not modelled.

use kn_math::Complex;
use kn_units::{Amps, NewtonMeters, RadiansPerSecond, VoltAmperes, Volts, Watts};

use super::phase;
use kn_net_core::stamp::{add, at, between};
use kn_net_core::{Ctx, Element, Node, PortKind};

/// A three-phase generator: terminals A, B, C and its star point.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Generator {
    terminals: [Node; 4],
    /// EMF per phase per rad/s of shaft speed, V·s/rad.
    lambda: f64,
    /// Stator resistance, Ω.
    resistance: f64,
    /// Sub-transient inductance, H (X″d at rated frequency over ω).
    inductance: f64,
    pole_pairs: f64,
    rate: f64,
    angle: f64,
    currents: [Complex; 3],
    power: f64,
    torque: f64,
}

impl Generator {
    /// A generator rated `rating` at line voltage `line` with `poles` poles at `rated_speed`, its sub-transient
    /// reactance `x_d` per unit, and its EMF at rated speed `emf` (line-to-neutral; `line/√3` at no load).
    #[must_use]
    pub fn new(
        terminals: [Node; 4],
        rating: VoltAmperes,
        line: Volts,
        poles: u8,
        rated_speed: RadiansPerSecond,
        x_d: f64,
        emf: Volts,
    ) -> Self {
        let z_base = line.value() * line.value() / rating.value();
        let pole_pairs = f64::from(poles) / 2.0;
        let omega = rated_speed.value() * pole_pairs;
        let x = x_d * z_base;
        Self {
            terminals,
            lambda: emf.value() / rated_speed.value(),
            resistance: 0.15 * x,
            inductance: x / omega,
            pole_pairs,
            rate: 0.0,
            angle: 0.0,
            currents: [Complex::ZERO; 3],
            power: 0.0,
            torque: 0.0,
        }
    }

    /// The electrical angular frequency at the shaft's speed now: hand it to the network.
    #[must_use]
    pub fn electrical_speed(&self) -> RadiansPerSecond {
        RadiansPerSecond::new(self.rate * self.pole_pairs)
    }

    fn impedance(&self, ctx: &Ctx) -> Complex {
        Complex::new(self.resistance, ctx.omega.value() * self.inductance)
    }

    fn currents_at(&self, ctx: &Ctx, v: &[Complex]) -> [Complex; 3] {
        let y = Complex::ONE / self.impedance(ctx);
        core::array::from_fn(|k| (phase(k).scale(self.lambda * self.rate) - (at(v, k) - at(v, 3))) * y)
    }

    /// The current out of each phase terminal (RMS).
    #[must_use]
    pub fn currents(&self) -> [Amps; 3] {
        self.currents.map(|c| Amps::new(c.abs()))
    }

    /// The electrical power converted (air gap).
    #[must_use]
    pub fn power(&self) -> Watts {
        Watts::new(self.power)
    }

    /// The torque its stator puts on its shaft (negative: it brakes the prime mover).
    #[must_use]
    pub fn torque(&self) -> NewtonMeters {
        NewtonMeters::new(self.torque)
    }

    /// Its EMF per phase now (RMS).
    #[must_use]
    pub fn emf(&self) -> Volts {
        Volts::new(self.lambda * self.rate)
    }

    fn air_gap(&self, i: &[Complex; 3]) -> f64 {
        i.iter().enumerate().map(|(k, &ik)| (phase(k).scale(self.lambda * self.rate) * ik.conj()).re).sum()
    }
}

impl Element<Complex> for Generator {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn eval(&self, ctx: &Ctx, v: &[Complex], flows: &mut [Complex], jac: &mut [Complex]) {
        let y = Complex::ONE / self.impedance(ctx);
        for k in 0..3 {
            // Each phase: a branch from the terminal to the star point carrying −I_k, plus its EMF's injection.
            let i_into = (at(v, k) - at(v, 3)) * y;
            between(flows, jac, 4, (k, 3), i_into, y);
            let e = phase(k).scale(self.lambda * self.rate) * y;
            add(flows, k, -e);
            add(flows, 3, e);
        }
    }

    // Its commit is a function of its potentials and the step alone (exact latency).
    fn steady(&self) -> bool {
        true
    }

    // Exact latency: its stamp reads its speed; its flux and impedance are fixed.
    fn stamp_key(&self) -> Option<u64> {
        Some(self.rate.to_bits())
    }

    fn commit(&mut self, ctx: &Ctx, v: &[Complex]) {
        self.currents = self.currents_at(ctx, v);
        self.power = self.air_gap(&self.currents);
        self.torque = self.effort(ctx, v);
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

    fn effort(&self, ctx: &Ctx, v: &[Complex]) -> f64 {
        // τ = −Σ Re(λ_k I_k*): the air-gap power over the speed, without dividing by it.
        let i = self.currents_at(ctx, v);
        -i.iter().enumerate().map(|(k, &ik)| (phase(k).scale(self.lambda) * ik.conj()).re).sum::<f64>()
    }
}
