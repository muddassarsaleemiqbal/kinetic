//! A governor that is all iron (`machines-engines.md` §3.5): two weights swung round by the engine fly out against a spring and pull the fuel
//! rack shut. It has no memory of how long the engine has run slow, so it always has some droop: more load needs the weights further
//! in, which only a lower speed gives.
//!
//! ```text
//! weights over spring:   u* = (1 − (ω/ω_set)²) / 2R                    (R the droop, small; a mass on a circle pulls by ω²)
//! rack:                  u″ = ω_n² (u* − u) − 2 ζ ω_n u′ − dry friction
//! ```
//!
//! Dry friction in its sleeve and links holds the rack until the weights pull harder than it: a clean one moves for a change of a
//! few tenths of a per cent in speed. A worn or a dirty one waits for more, comes late and too far, and the engine **hunts**.
//!
//! The figures are **estimates** of a small engine's (`docs/decisions.md` §1168).

/// The weights and their spring, as they stand.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Flyweights {
    /// How fast they swing on their spring at the set speed, rad/s, and how damped that is, a share of critical.
    pub swing: (f64, f64),
    /// The change of speed that their dry friction swallows, a share of the set speed.
    pub sticks: f64,
    /// How fast the rack moves, 1/s.
    rate: f64,
}

impl Flyweights {
    /// A small engine's in good order.
    #[must_use]
    pub const fn new() -> Self {
        Self { swing: (45.0, 0.7), sticks: 0.002, rate: 0.0 }
    }

    /// Moves the rack from `rack` over `dt` with the engine at `ratio` of the set speed and the governor of `droop`; where it is then.
    pub(super) fn step(&mut self, rack: f64, ratio: f64, droop: f64, dt: f64) -> f64 {
        let (natural, damped) = self.swing;
        let droop = droop.max(1e-3);
        let wants = (1.0 - ratio * ratio) / (2.0 * droop);
        let pull = natural * natural * (wants - rack);
        let held = natural * natural * self.sticks / droop;
        // Implicit in the spring and the damping, so that a stiff governor stands still at any step.
        let free = self.rate + dt * pull;
        let slows = dt * held;
        let past = if free.abs() <= slows { 0.0 } else { free - slows.copysign(free) };
        self.rate = past / (1.0 + dt * 2.0 * damped * natural + dt * dt * natural * natural);
        let to = rack + self.rate * dt;
        if !(0.0..=1.0).contains(&to) {
            self.rate = 0.0;
        }
        to.clamp(0.0, 1.0)
    }
}

impl Default for Flyweights {
    fn default() -> Self {
        Self::new()
    }
}
