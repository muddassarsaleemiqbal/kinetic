//! A single-phase induction motor with a capacitor in its starting winding: what turns a workshop's compressor, saw or pump off a
//! socket (`machines.md` §9.2, question 5).
//!
//! One winding makes a field that swings to and fro and starts nothing. Taken as two half-size fields turning against each other
//! (Fitzgerald, Kingsley & Umans, *Electric Machinery*, 6th ed., §9.1 to §9.3), each with its own rotor circuit, the forward one pulls the more once
//! the shaft turns that way, or backwards if it is pushed that way. A second winding, a quarter turn from the first and with a
//! capacitor to bring its current ahead, leans the fields to one side at standstill. A centrifugal switch on the shaft takes
//! it out near speed, since it would burn.
//!
//! - **Circuit.** `Z_f = ½ (jX_m ∥ (R₂/s + jX₂))` and `Z_b` the same at `2 − s`, referred to the main winding; the starting winding has `a`
//!   times its turns. With `F = I_m − j a I_a` and `B = I_m + j a I_a` what drives each field,
//!   `V = Z₁ I_m + Z_f F + Z_b B` and `V = (Z_a + Z_C) I_a + j a (Z_f F − Z_b B)`.
//! - **Torque:** `(p / ω) (|F|² Re Z_f − |B|² Re Z_b)`, its mean over a cycle: a real one also shakes at twice the supply's frequency.
//! - **A run capacitor** ([`SinglePhaseMotor::with_run`]): a small one across the starting capacitor and its switch, in for good. The second winding then works all the time, and at the load its
//!   maker sized it for, the backward field is all but gone: less heat in the cage, less current for the same work, and next to no hum.
//! - **Faults:** the capacitor open (dried out) and the switch stuck shut or stuck open.
//!
//! The core's loss is a resistance across the terminals.

use kn_math::Complex;
use kn_units::{Amps, Farads, Kelvin, NewtonMeters, Ohms, RadiansPerSecond, Watts};

use super::motor::{MotorCircuit, OMEGA_FLOOR, cage_factor, copper_factor};
use kn_net_core::stamp::{at, between};
use kn_net_core::{Ctx, Element, Node, PortKind};

/// The starting winding: its turns over the main one's, its own resistance (at 20 °C) and leakage reactance, and the capacitor in it.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Starting {
    /// Its turns over the main winding's.
    pub turns: f64,
    /// Its resistance at 20 °C.
    pub resistance: Ohms,
    /// Its leakage reactance at the rated frequency.
    pub reactance: Ohms,
    /// Its capacitor.
    pub capacitor: Farads,
    /// The capacitor's own resistance.
    pub loss: Ohms,
    /// The shares of synchronous speed over which its switch opens and below which it shuts again.
    pub switch: (f64, f64),
}

/// How its centrifugal switch is.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Switch {
    /// Working.
    #[default]
    Works,
    /// Welded shut: the starting winding stays in.
    Welded,
    /// Stuck open: it never comes in.
    Open,
}

/// The two fields' shares of the main winding's impedance.
#[derive(Clone, Copy)]
struct Fields {
    forward: Complex,
    backward: Complex,
}

/// What its windings carry per volt at its terminals.
#[derive(Clone, Copy)]
struct Carried {
    main: Complex,
    starting: Complex,
    fields: Fields,
}

/// A capacitor-start motor between a line and a neutral.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct SinglePhaseMotor {
    terminals: [Node; 2],
    circuit: MotorCircuit,
    starting: Starting,
    /// How its switch is, and whether it is shut.
    switch: Switch,
    shut: bool,
    capacitor_open: bool,
    /// Its run capacitor, if it has one.
    #[serde(default)]
    run: Option<Farads>,
    hot: f64,
    hot_cage: f64,
    rate: f64,
    angle: f64,
    volts: Complex,
    currents: [Complex; 2],
    torque: f64,
    losses: [f64; 3],
}

impl SinglePhaseMotor {
    /// A motor between `line` and `neutral`, its main winding `circuit` (whose `rc` lies across its terminals), at rest.
    #[must_use]
    pub fn new([line, neutral]: [Node; 2], circuit: MotorCircuit, starting: Starting) -> Self {
        Self {
            terminals: [line, neutral],
            circuit,
            starting,
            switch: Switch::Works,
            shut: true,
            capacitor_open: false,
            run: None,
            hot: 1.0,
            hot_cage: 1.0,
            rate: 0.0,
            angle: 0.0,
            volts: Complex::ZERO,
            currents: [Complex::ZERO; 2],
            torque: 0.0,
            losses: [0.0; 3],
        }
    }

    /// The same with a run capacitor of `run` in its second winding for good.
    #[must_use]
    pub const fn with_run(mut self, run: Farads) -> Self {
        self.run = Some(run);
        self
    }

    /// Fits a run capacitor, or takes it off.
    pub const fn set_run(&mut self, run: Option<Farads>) {
        self.run = run;
    }

    /// Sets how its centrifugal switch is.
    pub const fn set_switch(&mut self, switch: Switch) {
        self.switch = switch;
    }

    /// Opens its capacitor (dried out) or puts in a good one.
    pub const fn set_capacitor(&mut self, good: bool) {
        self.capacitor_open = !good;
    }

    /// Whether its starting winding is in.
    #[must_use]
    pub fn starting(&self) -> bool {
        !self.capacitor_open
            && match self.switch {
                Switch::Works => self.shut,
                Switch::Welded => true,
                Switch::Open => false,
            }
    }

    /// Sets its windings' temperature and its cage's, which set their resistances.
    pub fn set_temperatures(&mut self, windings: Kelvin, cage: Kelvin) {
        (self.hot, self.hot_cage) = (copper_factor(windings), cage_factor(cage));
    }

    /// The current it draws.
    #[must_use]
    pub fn current(&self) -> Amps {
        let [main, starting] = self.currents;
        Amps::new((main + starting).abs())
    }

    /// Its main and its starting winding's currents.
    #[must_use]
    pub fn currents(&self) -> [Amps; 2] {
        self.currents.map(|i| Amps::new(i.abs()))
    }

    /// The complex power it draws.
    #[must_use]
    pub fn input(&self) -> Complex {
        let [main, starting] = self.currents;
        self.volts * (main + starting).conj() + Complex::real(self.volts.norm_sqr() * self.core())
    }

    /// Its torque on its shaft at the last commit, its mean over a cycle, along the way its starting winding turns it.
    #[must_use]
    pub const fn torque(&self) -> NewtonMeters {
        NewtonMeters::new(self.torque)
    }

    /// Its shaft's rate.
    #[must_use]
    pub const fn speed(&self) -> RadiansPerSecond {
        RadiansPerSecond::new(self.rate)
    }

    /// Its windings', its cage's and its core's loss at the last commit: what heats it.
    #[must_use]
    pub fn losses(&self) -> [Watts; 3] {
        self.losses.map(Watts::new)
    }

    fn core(&self) -> f64 {
        self.circuit.rc.map_or(0.0, |r| 1.0 / r.value())
    }

    fn pole_pairs(&self) -> f64 {
        f64::from(self.circuit.poles) / 2.0
    }

    /// What its windings carry per volt at electrical frequency `omega`.
    fn carried(&self, omega: f64) -> Carried {
        let c = &self.circuit;
        let w = kn_math::det::max(omega.abs(), OMEGA_FLOOR);
        let k = w / kn_math::det::max(c.rated.value(), OMEGA_FLOOR);
        let slip = (w - self.pole_pairs() * self.rate) / w;
        // Each rotor branch as an admittance, smooth through its field's own speed.
        let field = |s: f64| {
            let rotor = {
                let (r2, x2) = c.rotor(s * k, self.hot_cage);
                Complex::real(s) / Complex::new(r2, s * k * x2)
            };
            (Complex::ONE / (Complex::new(0.0, -1.0 / (k * c.xm.value())) + rotor)).scale(0.5)
        };
        let fields = Fields { forward: field(slip), backward: field(2.0 - slip) };
        let both = fields.forward + fields.backward;
        let main = Complex::new(c.r1.value() * self.hot, k * c.x1.value()) + both;
        let s = &self.starting;
        let winding = Complex::new(s.resistance.value() * self.hot, k * s.reactance.value());
        let start = Complex::new(s.loss.value(), -1.0 / (w * kn_math::det::max(s.capacitor.value(), 1e-12)));
        // What the run capacitor passes for each volt.
        let run = self.run.map(|c| Complex::new(0.0, w * c.value()));
        let behind = match (self.starting(), run) {
            (false, None) => return Carried { main: Complex::ONE / main, starting: Complex::ZERO, fields },
            (true, None) => start,
            (false, Some(y)) => Complex::ONE / y,
            (true, Some(y)) => Complex::ONE / (Complex::ONE / start + y),
        };
        let across = winding + behind + both.scale(s.turns * s.turns);
        // V = Z_m I_m − M I_a and V = M I_m + Z_a I_a, with M = j a (Z_f − Z_b).
        let m = Complex::new(0.0, s.turns) * (fields.forward - fields.backward);
        let det = main * across + m * m;
        Carried { main: (across + m) / det, starting: (main - m) / det, fields }
    }

    /// The torque with `volts` across it.
    fn torque_at(&self, omega: f64, carried: &Carried, volts: Complex) -> f64 {
        let [f, b] = self.gaps(carried, volts);
        self.pole_pairs() / kn_math::det::max(omega.abs(), OMEGA_FLOOR) * (f - b)
    }

    /// The power each field takes across the air gap, forward and backward.
    fn gaps(&self, carried: &Carried, volts: Complex) -> [f64; 2] {
        let (main, across) = (carried.main * volts, Complex::new(0.0, self.starting.turns) * carried.starting * volts);
        [
            (main - across).norm_sqr() * carried.fields.forward.re,
            (main + across).norm_sqr() * carried.fields.backward.re,
        ]
    }
}

impl Element<Complex> for SinglePhaseMotor {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn eval(&self, ctx: &Ctx, v: &[Complex], flows: &mut [Complex], jac: &mut [Complex]) {
        let carried = self.carried(ctx.omega.value());
        let y = carried.main + carried.starting + Complex::real(self.core());
        between(flows, jac, 2, (0, 1), (at(v, 0) - at(v, 1)) * y, y);
    }

    fn steady(&self) -> bool {
        // Its switch moves at a commit.
        false
    }

    fn commit(&mut self, ctx: &Ctx, v: &[Complex]) {
        let omega = ctx.omega.value();
        let carried = self.carried(omega);
        self.volts = at(v, 0) - at(v, 1);
        self.currents = [carried.main * self.volts, carried.starting * self.volts];
        self.torque = self.torque_at(omega, &carried, self.volts);
        let [f, b] = self.gaps(&carried, self.volts);
        let synchronous = kn_math::det::max(omega.abs(), OMEGA_FLOOR) / self.pole_pairs();
        let slip = 1.0 - self.rate / synchronous;
        let [main, starting] = self.currents.map(Complex::norm_sqr);
        let copper = (main * self.circuit.r1.value() + starting * self.starting.resistance.value()) * self.hot;
        self.losses = [copper, slip * f + (2.0 - slip) * b, self.volts.norm_sqr() * self.core()];
        let (opens, shuts) = self.starting.switch;
        let share = self.rate.abs() / synchronous;
        if share > opens {
            self.shut = false;
        } else if share < shuts {
            self.shut = true;
        }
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
        let omega = ctx.omega.value();
        self.torque_at(omega, &self.carried(omega), at(v, 0) - at(v, 1))
    }
}

#[cfg(test)]
mod tests;
