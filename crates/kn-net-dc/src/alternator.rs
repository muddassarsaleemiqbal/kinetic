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
//!
//! **A failed diode** ([`DiodeFault`]) is stated against the six-diode bridge switched in time (the machine's star
//! behind its resistance and reactance, a 14.4 V bus, 1,000 to 6,000 rpm; `docs/decisions.md`):
//! - *Open:* the phase gives only its other half-wave. The share of its current left is
//!   `1 − ½ e^(−(e − 1)/1.4)` of the healthy one's, `e` the EMF over the bus and two drops, within 3 points: a third
//!   lost at a fast idle, little at speed, where the reactance keeps the other phases conducting.
//! - *Shorted:* the phase is tied to B+, so the other two short through it every turn: about a seventh of the output
//!   is left, and the short's current `E/Z` heats the stator and the good diodes, and drags the shaft, whatever the
//!   bus takes. Stopped, the battery feeds the field back through it (the bridge's field diodes and the regulator),
//!   a few amperes that flatten it overnight.
//!
//! **Its brushes** wear down on their slip rings as a starter's do on its commutator, by how far these turn and by the field's charge (`machine/brushes.rs`): over their last tenth
//! they float, the field's current falls with their contact, and the bus with it, until the battery feeds everything alone.
//!
//! The bridge's current is not smooth ([`Alternator::ripple`]): sound, it dips a seventh six times a turn of the field,
//! which the battery swallows. With a diode open it stops and starts once a turn, from as deep as the whole output at
//! idle to over half as much again at speed (`1.7 − 0.8 e^(−(e − 1)/2.6)` of the sound bridge's), and shorted by half
//! the sound output: across the battery's resistance, the volts that a tester finds and that whine in a radio.
//! DC-14 of `tools/validate` holds both to ngspice.

use kn_units::{
    Amps, Henries, Hertz, Kelvin, NewtonMeters, Ohms, RadiansPerSecond, Seconds, VoltSecondsPerRadian, Volts,
};

use kn_net_core::stamp::{at, between, soft_positive};
use kn_net_core::{Branch, Ctx, Element, Node, PortKind};

use crate::machine::{Saturation, Wear, zoh};

/// The smoothing of the bridge's cut-off, A.
const SMOOTH: f64 = 0.01;

/// The charge through its slip rings, C, and their turning, rad, that each alone would wear its brushes out: some 5,000 hours at 6,000 rpm together (an estimate of the class).
const BRUSHES: (f64, f64) = (2.5e8, 1.5e10);

/// What is left of the output with a diode shorted.
const SHORTED: f64 = 0.15;

/// A diode of the bridge failed.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum DiodeFault {
    /// Burnt open.
    Open,
    /// Failed short.
    Shorted,
}

/// What the bridge leaves on its current.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Ripple {
    /// From its least to its most.
    pub swing: Amps,
    /// How often it repeats.
    pub rate: Hertz,
}

/// The swing of a sound bridge's current, and of one with a shorted diode's, of the sound one's mean.
const SOUND_SWING: f64 = 0.14;
const SHORTED_SWING: f64 = 0.5;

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
    fault: Option<DiodeFault>,
    /// The bus's voltage and the bridge's current at the last commit.
    bus: f64,
    given: f64,
    /// What it takes from the battery through a shorted diode, stopped, A.
    drain: f64,
    /// Its brushes.
    #[serde(default = "brushes")]
    brushes: Wear,
}

/// New brushes.
const fn brushes() -> Wear {
    Wear { life: Some(BRUSHES), ..Wear::NONE }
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
            fault: None,
            bus: 14.4,
            given: 0.0,
            drain: 0.0,
            brushes: brushes(),
        }
    }

    /// The share of its brushes gone.
    #[must_use]
    pub const fn brushes_worn(&self) -> f64 {
        self.brushes.worn
    }

    /// Wears its brushes as `time` more at `rate` and the field's present current would, or, with no time, fits new ones.
    pub fn wear_brushes(&mut self, rate: RadiansPerSecond, time: Seconds) {
        if time.value() > 0.0 {
            self.brushes.wear(self.field_current * time.value(), rate.value() * time.value());
        } else {
            self.brushes = brushes();
        }
    }

    /// The same with its regulator set to hold `volts` at 25 °C, as a 24 V machine's is to 28.
    #[must_use]
    pub fn holding(mut self, volts: Volts) -> Self {
        self.slope *= volts.value() / self.set.value();
        (self.set, self.bus) = (volts, volts.value());
        self
    }

    /// Fails one of its bridge's diodes, or puts in a sound bridge.
    pub fn set_diode_fault(&mut self, fault: Option<DiodeFault>) {
        self.fault = fault;
    }

    /// Its bridge's failed diode, if one has.
    #[must_use]
    pub const fn diode_fault(&self) -> Option<DiodeFault> {
        self.fault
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

    /// The stator's impedance as the bus sees it, Ω.
    fn impedance(&self) -> f64 {
        let (r, l) = (self.stator.0.value(), self.stator.1.value());
        let x = self.poles * self.rate * l;
        kn_math::det::sqrt(r * r + x * x)
    }

    /// Its output current at bus voltage `v`, and the current's slope in `v` (negative).
    fn output(&self, v: f64) -> (f64, f64) {
        let z = self.impedance();
        let (i, slope) = soft_positive((self.rectified().value() - v) / z, SMOOTH);
        // A failed diode's share is taken at the bus's last voltage.
        let share = match self.fault {
            None => 1.0,
            Some(DiodeFault::Shorted) => SHORTED,
            Some(DiodeFault::Open) => 1.0 - 0.5 * kn_math::det::exp(-self.over() / 1.4),
        };
        (share * i, -share * slope / z)
    }

    /// How far its EMF is over the bus and two diodes at the last commit, as a share of them.
    fn over(&self) -> f64 {
        let drops = 2.0 * self.diode.value();
        let e = (self.rectified().value() + drops) / kn_math::det::max(self.bus + drops, 1e-3);
        kn_math::det::max(e - 1.0, 0.0)
    }

    /// The ripple on its current at the last commit: none stopped or below cut-in.
    #[must_use]
    pub fn ripple(&self) -> Ripple {
        let sound = soft_positive((self.rectified().value() - self.bus) / self.impedance(), SMOOTH).0;
        let (share, pulses) = match self.fault {
            None => (SOUND_SWING, 6.0),
            Some(DiodeFault::Open) => (1.7 - 0.8 * kn_math::det::exp(-self.over() / 2.6), 1.0),
            Some(DiodeFault::Shorted) => (SHORTED_SWING, 1.0),
        };
        let turns = self.poles * self.rate.abs() / core::f64::consts::TAU;
        Ripple { swing: Amps::new(share * sound), rate: Hertz::new(pulses * turns) }
    }

    /// The power a shorted diode's loop burns in the stator and the good diodes, W: `I² R + 2 V_d I` at `I = E/Z`.
    fn short_loss(&self) -> f64 {
        if self.fault != Some(DiodeFault::Shorted) {
            return 0.0;
        }
        let i = kn_math::det::max(self.rectified().value(), 0.0) / self.impedance();
        i * (i * self.stator.0.value() + 2.0 * self.diode.value())
    }

    /// The current it gives the bus, less what a shorted diode takes back with it stopped (then negative).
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
        NewtonMeters::new(self.drag(self.given))
    }

    /// Its shaft speed.
    #[must_use]
    pub const fn speed(&self) -> RadiansPerSecond {
        RadiansPerSecond::new(self.rate)
    }

    fn drag(&self, current: f64) -> f64 {
        let (phi, _) = self.field.2.flux(self.field_current);
        let sign = if self.rate < 0.0 { -1.0 } else { 1.0 };
        let short = self.short_loss() / kn_math::det::max(self.rate.abs(), 1.0);
        -sign * (self.k.value() * phi * current + short)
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
        between(flows, jac, 2, (0, 1), self.drain - i, -di);
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        let bus = at(v, 0) - at(v, 1);
        let given = self.output(bus).0;
        self.given = given;
        self.current = given - self.drain;
        self.bus = bus;
        let error = self.set_point().value() - bus;
        let (kp, ki) = self.gain;
        // The integral is held where the duty saturates (anti-windup).
        self.integral = kn_math::det::clamp(self.integral + ki * error * ctx.dt.value(), -kp * error, 1.0 - kp * error);
        self.duty = kn_math::det::clamp(kp * error + self.integral, 0.0, 1.0);
        let (r, l, _) = self.field;
        let volts = self.duty * kn_math::det::max(bus, 0.0);
        self.brushes.step(self.field_current, self.rate, ctx.dt.value());
        let contact = self.brushes.contact();
        // Off its rings, the field has only the diode across it.
        let (volts, r) = if contact > 0.0 { (volts, r.value() / contact) } else { (0.0, r.value()) };
        self.field_current = zoh(self.field_current, r, l.value(), ctx.dt.value(), volts).0;
        let stopped = self.rectified().value() < bus;
        self.drain = if self.fault == Some(DiodeFault::Shorted) && stopped { self.field_current } else { 0.0 };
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
