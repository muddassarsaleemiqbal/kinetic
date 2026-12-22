//! A small programmable controller on its rail (IEC 61131-2): 24 V inputs, relay outputs, and `kn-net-control`'s program between them; and a
//! time relay, which is one timer in a socket.
//!
//! - **Supply.** It runs from 19.2 V up (24 V less 20 %, the standard's range) and draws a few watts. Under that it stops: its outputs
//!   drop and it forgets what it was doing; when its supply is back it takes a second or two to start again.
//! - **Inputs** are type 1: on from 15 V, off to 5 V, and as they were between, drawing a few milliamperes, so a long wet cable's leakage does
//!   not turn one on.
//! - **Outputs** are contacts, open or closed, each between terminals of its own.
//!
//! It scans once a step, on the voltages at the step's end, and its contacts stand anew from the next step.

use kn_net_control::{Controller, Kind, Program, Timer};
use kn_net_core::stamp::{at, between};
use kn_net_core::{Ctx, Element, Node};
use kn_units::{Seconds, Volts};

/// The rail's lowest working voltage, and an input's on and off voltages (IEC 61131-2, 24 V DC and type 1).
const RUNS: f64 = 19.2;
const INPUT: (f64, f64) = (15.0, 5.0);
/// Its supply's and an input's conductances, S: 3 W and 3.2 mA at 24 V; and a closed contact's.
const DRAWS: f64 = 3.0 / 576.0;
const SENSES: f64 = 3.2e-3 / 24.0;
const CONTACT: f64 = 20.0;
/// How long it takes to start, s (an estimate; makers' take one to ten).
const STARTS: f64 = 1.5;

/// A controller with its terminals: the rail, its return, the inputs, and two for each output.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct LogicUnit {
    terminals: Vec<Node>,
    inputs: usize,
    controller: Controller,
    /// Its inputs' and outputs' words, and how long its supply has been right, s.
    sees: u32,
    closes: u32,
    powered: f64,
}

/// Bit `k` of `word`.
fn bit(word: u32, k: usize) -> bool {
    u32::try_from(k).ok().and_then(|k| word.checked_shr(k)).is_some_and(|w| w & 1 == 1)
}

impl LogicUnit {
    /// One on `rail` and `back` running `program`, its inputs from `I0` up at `inputs` and its outputs' contacts from `Q0` up between
    /// the pairs of `outputs`; no more than 32 of either are read.
    #[must_use]
    pub fn new([rail, back]: [Node; 2], program: Program, inputs: &[Node], outputs: &[[Node; 2]]) -> Self {
        let mut terminals = vec![rail, back];
        terminals.extend(inputs.iter().take(32));
        let count = terminals.len() - 2;
        terminals.extend(outputs.iter().take(32).flatten());
        Self { terminals, inputs: count, controller: Controller::new(program), sees: 0, closes: 0, powered: 0.0 }
    }

    /// The controller in it.
    #[must_use]
    pub const fn controller(&self) -> &Controller {
        &self.controller
    }

    /// Whether it is running.
    #[must_use]
    pub fn runs(&self) -> bool {
        self.powered >= STARTS
    }

    /// Whether input `k` is on.
    #[must_use]
    pub fn input(&self, k: usize) -> bool {
        bit(self.sees, k)
    }

    /// Whether output `k`'s contact is closed.
    #[must_use]
    pub fn output(&self, k: usize) -> bool {
        bit(self.closes, k)
    }

    /// Its branches: their terminals and conductances.
    fn branches(&self) -> impl Iterator<Item = ((usize, usize), f64)> + '_ {
        let first = 2 + self.inputs;
        let senses = (2..first).map(|k| ((k, 1), SENSES));
        let pairs = (first..self.terminals.len()).step_by(2).enumerate();
        let closes = pairs.map(|(k, a)| ((a, a + 1), if self.output(k) { CONTACT } else { 0.0 }));
        core::iter::once(((0, 1), DRAWS)).chain(senses).chain(closes)
    }
}

impl Element<f64> for LogicUnit {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let n = self.terminals.len();
        for ((p, q), g) in self.branches() {
            between(flows, jac, n, (p, q), g * (at(v, p) - at(v, q)), g);
        }
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        let back = at(v, 1);
        if at(v, 0) - back < RUNS {
            self.controller.stop();
            (self.sees, self.closes, self.powered) = (0, 0, 0.0);
            return;
        }
        self.powered += ctx.dt.value();
        let mut word = 0;
        for k in 0..self.inputs {
            let volts = at(v, k + 2) - back;
            let (on, off) = INPUT;
            let is = volts >= on || (volts > off && bit(self.sees, k));
            word |= u32::from(is) << u32::try_from(k).unwrap_or(31);
        }
        self.sees = word;
        self.closes = if self.runs() { self.controller.scan(word, ctx.dt) } else { 0 };
    }
}

/// A time relay (IEC 61812-1). Terminals: A1, A2, then its contact's two.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct TimeRelay {
    terminals: [Node; 4],
    rated: f64,
    timer: Timer,
}

impl TimeRelay {
    /// A relay for `rated` volts that times its coil's being fed as `kind` says, for `time`. An off-delay's contact stays its time by
    /// the charge it has stored, its supply gone.
    #[must_use]
    pub fn new(terminals: [Node; 4], rated: Volts, kind: Kind, time: Seconds) -> Self {
        Self { terminals, rated: rated.value().abs(), timer: Timer::new(kind, time) }
    }

    /// Whether its contact is closed.
    #[must_use]
    pub const fn closed(&self) -> bool {
        self.timer.on()
    }
}

impl Element<f64> for TimeRelay {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        // A watt and a half in its electronics.
        let g = 1.5 / (self.rated * self.rated).max(1.0);
        between(flows, jac, 4, (0, 1), g * (at(v, 0) - at(v, 1)), g);
        let g = if self.closed() { CONTACT } else { 0.0 };
        between(flows, jac, 4, (2, 3), g * (at(v, 2) - at(v, 3)), g);
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        // It works from 80 % of its rated voltage up (IEC 61812-1).
        self.timer.step((at(v, 0) - at(v, 1)).abs() >= 0.8 * self.rated, ctx.dt);
    }
}
