//! A vehicle alternator (`machines-electric.md` §2.2): a claw-pole generator, its six-diode bridge and its regulator,
//! seen from the DC bus as one element on a belt-driven shaft.
//!
//! ```text
//! E_rect = k Φ(i_f) |ω| − 2 V_d,      I = max(0, (E_rect − V) / Z),      Z = √(R_s² + (p ω L_s)²)
//! ```
//!
//! Below cut-in (`E_rect ≤ V`) it gives nothing; at speed the stator's reactance `p ω L_s` grows with the EMF and
//! the current levels off at about `k Φ / (p L_s)`: the self-limiting a claw-pole machine is built for (Bosch,
//! *Automotive Electrics and Automotive Electronics*, 5th ed., 2007, "Alternators"; the bridge as Mohan, Undeland &
//! Robbins, *Power Electronics*, 3rd ed., ch. 5, with its commutation folded into `Z`). The `max` is
//! `kn_net_core::stamp::soft_positive`, so Newton sees a smooth slope.
//!
//! The field is fed from the bus through the regulator, whose duty is proportional to its error from
//! `V_reg = 14.4 V − 24 mV/K (T − 25 °C)` (12 V: −4 mV/K a cell, the design's) and is sampled once a step; the field
//! winding moves by its exact RL step. The shaft feels `−k Φ I` (the converted power `E I` over `ω`).

use kn_units::{Amps, Henries, Kelvin, NewtonMeters, Ohms, RadiansPerSecond, VoltSecondsPerRadian, Volts};

use kn_net_core::stamp::{at, between, soft_positive};
use kn_net_core::{Branch, Ctx, Element, Node, PortKind};

use crate::machine::{Saturation, zoh};

/// The smoothing of the bridge's cut-off, A.
const SMOOTH: f64 = 0.01;

/// A vehicle alternator.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Alternator {
    terminals: [Node; 2],
    /// `k` at full flux, the stator's `R_s` and `L_s`, its pole pairs, and the drop of one diode.
    k: VoltSecondsPerRadian,
    stator: (Ohms, Henries),
    poles: f64,
    diode: Volts,
    /// The field's resistance, inductance and flux curve.
    field: (Ohms, Henries, Saturation),
    /// The regulator's set point at 25 °C, its slope (V/K), and its proportional (duty per volt) and integral (duty
    /// per volt-second) gains.
    set: Volts,
    slope: f64,
    gain: (f64, f64),
    integral: f64,
    temperature: f64,
    rate: f64,
    angle: f64,
    field_current: f64,
    duty: f64,
    current: f64,
}

impl Alternator {
    /// An alternator feeding `positive` (B+) against `negative`: `k` at full flux, stator `R_s`, `L_s` and pole
    /// pairs, the field's `R_f`, `L_f` and flux curve. Its regulator holds 14.4 V at 25 °C, and its diodes drop 0.9 V.
    #[must_use]
    pub fn new(
        (positive, negative): (Node, Node),
        k: VoltSecondsPerRadian,
        (resistance, inductance, poles): (Ohms, Henries, u8),
        field: (Ohms, Henries, Saturation),
    ) -> Self {
        Self {
            terminals: [positive, negative],
            k,
            stator: (resistance, inductance),
            poles: f64::from(poles),
            diode: Volts::new(0.9),
            field,
            set: Volts::new(14.4),
            slope: -0.024,
            gain: (0.5, 5.0),
            integral: 0.0,
            temperature: 298.15,
            rate: 0.0,
            angle: 0.0,
            field_current: 0.0,
            duty: 0.0,
            current: 0.0,
        }
    }

    /// Sets the regulator's temperature (its set point follows).
    pub fn set_temperature(&mut self, t: Kelvin) {
        self.temperature = t.value();
    }

    /// The regulator's set point now.
    #[must_use]
    pub fn set_point(&self) -> Volts {
        Volts::new(self.set.value() + self.slope * (self.temperature - 298.15))
    }

    /// The bridge's open-circuit voltage at its present field and speed.
    #[must_use]
    pub fn rectified(&self) -> Volts {
        let (phi, _) = self.field.2.flux(self.field_current);
        Volts::new(self.k.value() * phi * self.rate.abs() - 2.0 * self.diode.value())
    }

    /// Its output current at bus voltage `v`, and the current's slope in `v` (negative).
    fn output(&self, v: f64) -> (f64, f64) {
        let (r, l) = (self.stator.0.value(), self.stator.1.value());
        let x = self.poles * self.rate * l;
        let z = kn_math::det::sqrt(r * r + x * x);
        let (i, slope) = soft_positive((self.rectified().value() - v) / z, SMOOTH);
        (i, -slope / z)
    }

    /// Its output current.
    #[must_use]
    pub const fn current(&self) -> Amps {
        Amps::new(self.current)
    }

    /// Its field current.
    #[must_use]
    pub const fn field_current(&self) -> Amps {
        Amps::new(self.field_current)
    }

    /// The regulator's duty, 0 to 1.
    #[must_use]
    pub const fn duty(&self) -> f64 {
        self.duty
    }

    /// The torque its shaft feels (against its rotation).
    #[must_use]
    pub fn torque(&self) -> NewtonMeters {
        NewtonMeters::new(self.drag(self.current))
    }

    /// Its shaft speed.
    #[must_use]
    pub const fn speed(&self) -> RadiansPerSecond {
        RadiansPerSecond::new(self.rate)
    }

    fn drag(&self, current: f64) -> f64 {
        let (phi, _) = self.field.2.flux(self.field_current);
        let sign = if self.rate < 0.0 { -1.0 } else { 1.0 };
        -sign * self.k.value() * phi * current
    }
}

impl Element<f64> for Alternator {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn branches(&self) -> &[Branch] {
        &[Branch::Pair(0, 1)]
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        // It drives current out of B+: the flow into it there is −I, rising with the bus voltage.
        let (i, di) = self.output(at(v, 0) - at(v, 1));
        between(flows, jac, 2, (0, 1), -i, -di);
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        let bus = at(v, 0) - at(v, 1);
        self.current = self.output(bus).0;
        let error = self.set_point().value() - bus;
        let (kp, ki) = self.gain;
        // The integral is held where the duty saturates (anti-windup).
        self.integral = kn_math::det::clamp(self.integral + ki * error * ctx.dt.value(), -kp * error, 1.0 - kp * error);
        self.duty = kn_math::det::clamp(kp * error + self.integral, 0.0, 1.0);
        let (r, l, _) = self.field;
        let volts = self.duty * kn_math::det::max(bus, 0.0);
        self.field_current = zoh(self.field_current, r.value(), l.value(), ctx.dt.value(), volts).0;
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
        self.drag(self.output(at(v, 0) - at(v, 1)).0)
    }
}
