//! A solar charge controller and an inverter: what stands between a string of panels, a battery and a house's loads.
//!
//! **The charge controller** holds its input at a voltage of its own choosing and hunts for the one that gives the most
//! power, a step at a time: it goes on the same way while the power rises and turns back when it falls (perturb and observe;
//! Femia, Petrone, Spagnuolo & Vitelli, *IEEE Trans. Power Electronics* 20, 2005). Between two steps it stands still for one
//! watch, and what the power does meanwhile is the sky's own change, which it takes off what the next step does (D. Sera et
//! al., "Improved MPPT method for rapidly changing environmental conditions", IEEE ISIE 2006): without that a rising sun
//! looks like a step the right way, and it walks off. What it takes in, less its losses, goes
//! out at whatever voltage the battery stands at, one step later. A battery at its charging voltage is held there by letting
//! the input climb towards its open circuit, and no more current goes out than the controller is rated for.
//!
//! **The inverter** draws its load's power, over its efficiency, and its own idle power, at whatever voltage it has, and
//! switches off where that falls under its cut-off until it has come back up.

use kn_units::{Amps, Volts, Watts};

use kn_net_core::stamp::{at, between};
use kn_net_core::{Branch, Ctx, Element, Node};

/// How stiffly it holds its input, S.
const HOLDS: f64 = 10.0;
/// How long it watches between steps, s, and a step as a share of its input's voltage.
const WATCHES: f64 = 0.1;
const STEP: f64 = 0.004;
/// The least input it works at, V.
const LEAST: f64 = 5.0;

/// A maximum-power-point charge controller: input +, input −, output +, output −.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Tracker {
    terminals: [Node; 4],
    /// The share of the power that gets through.
    efficiency: f64,
    /// The battery's charging voltage, and the most current out.
    charges_to: Volts,
    most: Amps,
    /// The most its input stands, V: over it the controller is broken.
    withstands: Volts,
    broken: bool,
    /// The voltage it holds its input at, V, which way it last went, and the power then and the time since.
    holds: f64,
    way: f64,
    last: f64,
    since: f64,
    /// Whether it has stood still since its last step, and what the power did meanwhile.
    stood: bool,
    drift: f64,
    /// The current it gives, A.
    out: f64,
    taken: Watts,
}

impl Tracker {
    /// A controller of `efficiency` charging a battery to `charges_to` at up to `most`, its input rated for `withstands`.
    #[must_use]
    pub fn new(
        input: [Node; 2],
        output: [Node; 2],
        efficiency: f64,
        (charges_to, most): (Volts, Amps),
        withstands: Volts,
    ) -> Self {
        let ([a, b], [c, d]) = (input, output);
        Self {
            terminals: [a, b, c, d],
            efficiency,
            charges_to,
            most,
            withstands,
            broken: false,
            holds: 0.7 * withstands.value(),
            way: -1.0,
            last: 0.0,
            since: 0.0,
            stood: false,
            drift: 0.0,
            out: 0.0,
            taken: Watts::ZERO,
        }
    }

    /// The same, not yet started: its input stands at the string's open circuit.
    #[must_use]
    pub fn waiting(mut self) -> Self {
        self.holds = f64::MAX;
        self
    }

    /// Sets the most current it gives: none, and it stands by with its input at the string's open circuit.
    pub const fn set_most(&mut self, most: Amps) {
        self.most = most;
    }

    /// The power it took in, at the last commit.
    #[must_use]
    pub fn taken(&self) -> Watts {
        self.taken
    }

    /// The current it gives the battery.
    #[must_use]
    pub fn gives(&self) -> Amps {
        Amps::new(self.out)
    }

    /// Whether its input went over what it withstands: a string too long for a cold bright morning.
    #[must_use]
    pub fn broken(&self) -> bool {
        self.broken
    }

    /// The current in at `v`, A, and its slope, S.
    fn takes(&self, v: f64) -> (f64, f64) {
        if self.broken || v <= self.holds { (0.0, 0.0) } else { ((v - self.holds) * HOLDS, HOLDS) }
    }
}

impl Element<f64> for Tracker {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn branches(&self) -> &[Branch] {
        &[Branch::Pair(0, 1), Branch::Pair(2, 3)]
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (i, g) = self.takes(at(v, 0) - at(v, 1));
        between(flows, jac, 4, (0, 1), i, g);
        between(flows, jac, 4, (2, 3), -self.out, 0.0);
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        let (input, output) = (at(v, 0) - at(v, 1), at(v, 2) - at(v, 3));
        self.broken |= input > self.withstands.value();
        let power = input * self.takes(input).0;
        self.taken = Watts::new(power);
        self.out = if output > 1.0 { (self.efficiency * power / output).min(self.most.value()) } else { 0.0 };
        self.since += ctx.dt.value();
        if self.since < WATCHES {
            return;
        }
        self.since = 0.0;
        let step = STEP * self.holds.max(LEAST);
        if output > self.charges_to.value() || self.out >= self.most.value() {
            // Enough: the input climbs, and gives less.
            self.holds += step * (1.0 + 10.0 * (output - self.charges_to.value()).clamp(0.0, 1.0));
            self.stood = false;
        } else if power <= 0.0 {
            // It looks for more than the string has: it comes down until something comes.
            self.holds -= step;
            self.stood = false;
        } else if self.stood {
            self.drift = power - self.last;
            self.stood = false;
            self.holds += self.way * step;
        } else {
            // What its own step did, the sky's drift taken off.
            if power - self.last - self.drift < 0.0 {
                self.way = -self.way;
            }
            self.stood = true;
        }
        self.holds = self.holds.min(input.max(LEAST)).max(LEAST);
        self.last = power;
    }
}

/// An inverter's DC side.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Inverter {
    terminals: [Node; 2],
    /// The share of what it draws that its load gets.
    efficiency: f64,
    /// What it draws with nothing on it.
    idle: Watts,
    /// The voltage it switches off under, and the one it comes back at.
    cut_off: (Volts, Volts),
    load: Watts,
    on: bool,
    volts: f64,
    draws: Amps,
}

impl Inverter {
    /// An inverter of `efficiency` that draws `idle` with nothing on it and switches off under `cut_off.0` till
    /// `cut_off.1`, on a supply at `volts`.
    #[must_use]
    pub fn new(
        [positive, negative]: [Node; 2],
        efficiency: f64,
        idle: Watts,
        cut_off: (Volts, Volts),
        volts: Volts,
    ) -> Self {
        let terminals = [positive, negative];
        let volts = volts.value();
        Self { terminals, efficiency, idle, cut_off, load: Watts::ZERO, on: true, volts, draws: Amps::ZERO }
    }

    /// Sets the power its loads take.
    pub fn set_load(&mut self, load: Watts) {
        self.load = load;
    }

    /// Whether it runs.
    #[must_use]
    pub fn on(&self) -> bool {
        self.on
    }

    /// The current it draws, at the last commit.
    #[must_use]
    pub fn draws(&self) -> Amps {
        self.draws
    }

    /// What it draws at the voltage it last had, A.
    fn current(&self) -> f64 {
        if !self.on {
            return 0.0;
        }
        (self.load.value().max(0.0) / self.efficiency.max(0.01) + self.idle.value()) / self.volts.max(1.0)
    }
}

impl Element<f64> for Inverter {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn branches(&self) -> &[Branch] {
        &[Branch::Pair(0, 1)]
    }

    fn eval(&self, _: &Ctx, _: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        between(flows, jac, 2, (0, 1), self.current(), 0.0);
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        self.draws = Amps::new(self.current());
        self.volts = at(v, 0) - at(v, 1);
        let limit = if self.on { self.cut_off.0 } else { self.cut_off.1 };
        self.on = self.volts >= limit.value();
    }
}
