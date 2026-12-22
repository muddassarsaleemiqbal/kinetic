//! A starter motor's solenoid (`machines-electric.md` §2.2): two windings on one plunger that closes the motor's
//! contacts at the end of its travel and carries the pinion into mesh on the way.
//!
//! The pull-in winding, from the key's terminal through to the motor's, is heavy; the hold-in winding, from the key's
//! terminal to earth, is light. Until the contacts close, both pull. Once they close, the pull-in winding has the
//! battery at both ends and the hold-in winding holds alone, across a gap grown small. So it lets go at a voltage of
//! its own; and on a battery that sags below that under the motor, it lets go, the battery recovers, and it pulls in
//! again: the clicking of a flat battery. Each click is the plunger's travel, a state of its own (its place, its
//! speed and its windings' currents), so its rhythm is the plunger's and not the step's.
//!
//! The pull on the plunger is a gapped magnet's, `F = μ₀ A (N i)² / (2 g²)` (Fitzgerald, Kingsley and Umans, *Electric
//! Machinery*, 6th ed., §3.5), against its return spring and, past where they touch, its contacts' spring. The
//! windings' currents follow their voltage held through the step exactly, as a relay's coil does ([`crate::Relay`]); the
//! plunger is stepped on them in quarter milliseconds within the step. Where its contacts touch or part within a step,
//! what follows depends on what that does to the battery, which the next step finds: the plunger waits there, and the
//! rest of the step's time is added to its next.

use core::f64::consts::PI;

use kn_net_core::stamp::{at, between};
use kn_net_core::{Branch, Ctx, Element, Node};
use kn_units::{Kilograms, Meters, NewtonSecondsPerMeter, Newtons, NewtonsPerMeter, Ohms, Seconds, SquareMeters};

/// The magnetic constant, H/m.
const MU_0: f64 = 4e-7 * PI;
/// The longest step the plunger takes, s.
const INNER: f64 = 2.5e-4;

/// What a solenoid is built of.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SolenoidSpec {
    /// The pull-in and the hold-in windings' resistances.
    pub windings: [Ohms; 2],
    /// The turns of each.
    pub turns: f64,
    /// The time constant of their currents, `L / R`.
    pub lag: Seconds,
    /// The plunger's face.
    pub face: SquareMeters,
    /// How far it travels, and how far before its contacts touch.
    pub travel: Meters,
    /// See `travel`.
    pub touch: Meters,
    /// The gap left in its magnetic path at the end of its travel.
    pub residual: Meters,
    /// What moves: the plunger, its contact disc, the fork and the pinion.
    pub mass: Kilograms,
    /// Its return spring's force at rest and its rate, and its contact spring's rate.
    pub spring: (Newtons, NewtonsPerMeter),
    /// See `spring`.
    pub contact_spring: NewtonsPerMeter,
    /// The grease's drag on it.
    pub drag: NewtonSecondsPerMeter,
    /// Its closed contacts' resistance.
    pub contact: Ohms,
}

impl SolenoidSpec {
    /// A 12 V heavy starter's: 40 A in its pull-in winding and 9 A in its hold-in one, 10 mm of travel. The sizes are
    /// estimates of the class; they put its pull-in at 7.1 V and its letting go at 7.0 V, and a pull-in from 12 V takes
    /// some 10 ms.
    #[must_use]
    pub const fn heavy() -> Self {
        Self {
            windings: [Ohms::new(0.3), Ohms::new(1.3)],
            turns: 200.0,
            lag: Seconds::new(5e-3),
            face: SquareMeters::new(4.9e-4),
            travel: Meters::new(0.010),
            touch: Meters::new(0.008),
            residual: Meters::new(1.5e-3),
            mass: Kilograms::new(0.4),
            spring: (Newtons::new(80.0), NewtonsPerMeter::new(4e3)),
            contact_spring: NewtonsPerMeter::new(2e4),
            drag: NewtonSecondsPerMeter::new(20.0),
            contact: Ohms::new(3e-4),
        }
    }

    /// The pull, N, of `current` amperes through one winding with the plunger at `x`, m.
    fn pull(&self, current: f64, x: f64) -> f64 {
        let gap = self.residual.value() + (self.travel.value() - x);
        let drive = self.turns * current;
        0.5 * MU_0 * self.face.value() * drive * drive / (gap * gap)
    }

    /// The springs' push back at `x`, N.
    fn push(&self, x: f64) -> f64 {
        let (rest, rate) = self.spring;
        let pressed = (x - self.touch.value()).max(0.0);
        rest.value() + rate.value() * x + self.contact_spring.value() * pressed
    }
}

/// A starter solenoid. Terminals: battery, key, motor, earth. Battery to motor through its contacts, key to motor
/// through its pull-in winding, key to earth through its hold-in winding.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Solenoid {
    terminals: [Node; 4],
    spec: SolenoidSpec,
    /// The plunger's travel, m, and speed, m/s.
    x: f64,
    v: f64,
    /// The pull-in and hold-in windings' currents, A.
    currents: [f64; 2],
    closed: bool,
    /// How often its contacts have closed.
    clicks: u32,
    /// How far behind the network's time the plunger waits, s.
    behind: f64,
}

impl Solenoid {
    /// A solenoid at rest, its contacts open.
    #[must_use]
    pub const fn new(terminals: [Node; 4], spec: SolenoidSpec) -> Self {
        Self { terminals, spec, x: 0.0, v: 0.0, currents: [0.0; 2], closed: false, clicks: 0, behind: 0.0 }
    }

    /// Whether its contacts are closed.
    #[must_use]
    pub const fn closed(&self) -> bool {
        self.closed
    }

    /// How far its plunger has travelled.
    #[must_use]
    pub const fn travelled(&self) -> Meters {
        Meters::new(self.x)
    }

    /// How often its contacts have closed: its clicks.
    #[must_use]
    pub const fn clicks(&self) -> u32 {
        self.clicks
    }

    /// Winding `k`'s current at the end of a step from `volts` held across it, and its conductance.
    fn winding(&self, k: usize, volts: f64, dt: f64) -> (f64, f64) {
        let resistance = self.spec.windings.get(k).map_or(f64::INFINITY, |r| r.value());
        let e = libm::exp(-dt / self.spec.lag.value().max(1e-9));
        let g = (1.0 - e) / resistance;
        (g * volts + e * self.currents.get(k).copied().unwrap_or(0.0), g)
    }

    fn conductance(&self) -> f64 {
        if self.closed { 1.0 / self.spec.contact.value() } else { 0.0 }
    }

    /// Moves the plunger over `dt` as its windings' currents go to `settle`, up to where its contacts touch or part.
    fn moves(&mut self, dt: f64, settle: [f64; 2]) {
        let steps = libm::ceil(dt / INNER).max(1.0);
        let (h, start, lag) = (dt / steps, self.currents, self.spec.lag.value().max(1e-9));
        let after = |t: f64| {
            let e = libm::exp(-t / lag);
            [0, 1].map(|k| {
                let of = |c: [f64; 2]| c.get(k).copied().unwrap_or(0.0);
                of(settle) + (of(start) - of(settle)) * e
            })
        };
        let mut k = 0.0;
        while k < steps {
            let current: f64 = after((k + 0.5) * h).iter().sum();
            k += 1.0;
            let force = self.spec.pull(current, self.x) - self.spec.push(self.x);
            let m = self.spec.mass.value();
            self.v = (m * self.v + h * force) / (m + h * self.spec.drag.value());
            self.x += h * self.v;
            // Its stops take what is left of its speed.
            if self.x <= 0.0 || self.x >= self.spec.travel.value() {
                self.x = kn_math::det::clamp(self.x, 0.0, self.spec.travel.value());
                self.v = 0.0;
            }
            if (self.x >= self.spec.touch.value()) != self.closed {
                break;
            }
        }
        self.currents = after(k * h);
        self.behind = dt - k * h;
    }
}

impl Element<f64> for Solenoid {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    // Its contacts and its windings: the contacts' state moves only at the commit.
    fn branches(&self) -> &[Branch] {
        &[Branch::Pair(0, 2), Branch::Pair(1, 2), Branch::Pair(1, 3)]
    }

    fn eval(&self, ctx: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (dt, contacts) = (ctx.dt.value() + self.behind, self.conductance());
        between(flows, jac, 4, (0, 2), contacts * (at(v, 0) - at(v, 2)), contacts);
        for (k, (p, q)) in [(1, 2), (1, 3)].into_iter().enumerate() {
            let (i, g) = self.winding(k, at(v, p) - at(v, q), dt);
            between(flows, jac, 4, (p, q), i, g);
        }
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        let across = [at(v, 1) - at(v, 2), at(v, 1) - at(v, 3)];
        let [pull_in, hold_in] = self.spec.windings;
        let dt = ctx.dt.value() + self.behind;
        self.moves(dt, [across[0] / pull_in.value(), across[1] / hold_in.value()]);
        // No further behind than a step: contacts that would move faster than the network steps wait for it.
        self.behind = self.behind.min(ctx.dt.value());
        let touching = self.x >= self.spec.touch.value();
        if touching && !self.closed {
            self.clicks += 1;
        }
        self.closed = touching;
    }
}

#[cfg(test)]
mod tests;
