//! The rain cap on an upright stack: a steel flap hinged at the rim that its own weight shuts and the exhaust lifts (`PLAN.md` §21.2a).
//!
//! Nearly shut, the gas must leave by the curtain between the flap and the rim, `a = 2 A sin θ` at an angle `θ`, and the pressure `p` that
//! takes stands on the flap; wide open, only the jet's momentum on what the flap still shades of it:
//!
//! ```text
//! p = ½ ρ ((Q − ½ A d θ̇) / C)² (1 / a² − 1 / A²)                (C = 0.6, a sharp edge's contraction)
//! F = p A + ρ A (Q / A − ½ d θ̇ cos θ)² cos² θ
//! I θ¨ = ½ d (F − m g cos θ) − μ m g r,            I = m d² / 3
//! ```
//!
//! The engine's puffs ([`super::Breath`]) fill the silencer, and `Q` is what its pressure drives out through its own losses and the curtain
//! together, so a flap that slams shut is met by that pressure and no more. What an opening flap leaves behind it takes its share
//! of the gas, which damps its swing. So at idle the flap chatters on its rim, and under load it stands up in the jet. Its
//! angle at a step's end answers for its own force (found by halving).

use core::f64::consts::PI;

use kn_math::det;

use super::{Breath, Mouth};
use crate::gas::GAMMA_EXHAUST;

/// A sharp edge's contraction, and the slit a shut flap still leaves, as a share of the mouth: it hangs loose, some 5 mm off a 100 mm
/// rim (estimate).
const NARROWS: f64 = 0.6;
const SLIT: f64 = 0.2;
/// How far it opens, rad (80°).
const WIDE: f64 = 80.0 * PI / 180.0;
/// How much of its speed it keeps off the rim (estimate: a steel flap on a pipe's edge).
const BOUNCE: f64 = 0.2;
/// Its hinge: rusty steel's friction on a pin of this radius, m, and the rate below which the pin creeps, rad/s (estimates).
const PIN: (f64, f64, f64) = (0.3, 0.003, 0.5);
/// The air's pressure, for the gas's spring, Pa.
const AIR: f64 = 101_325.0;
/// The steps one step is taken in.
const PARTS: u32 = 8;

/// A rain cap.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct RainCap {
    /// The stack it is on.
    pub mouth: Mouth,
    /// The flap's mass, kg.
    pub mass: f64,
    /// Its angle over the mouth, rad, 0 shut, and its rate, rad/s.
    pub swing: (f64, f64),
    /// The speed its lip struck the rim or its stop at over the last step, m/s (0 if it did not).
    pub struck: f64,
    /// The pressure in the silencer over the air's, Pa.
    pub behind: f64,
    phase: f64,
}

impl RainCap {
    /// A flap of 2 mm steel, a sixth wider than its stack `mouth`.
    #[must_use]
    pub fn new(mouth: Mouth) -> Self {
        let across = 7.0 / 6.0 * mouth.bore;
        let mass = 0.25 * PI * across * across * 0.002 * 7_850.0;
        Self { mouth, mass, swing: (0.0, 0.0), struck: 0.0, behind: 0.0, phase: 0.0 }
    }

    /// The silencer's pressure after `h` s to `(angle, rate)`, rad and rad/s, with `flow` m³/s of gas at `density` coming, and the force
    /// on the flap, N.
    fn meets(&self, (angle, rate): (f64, f64), (flow, density): (f64, f64), h: f64) -> (f64, f64) {
        let (bore, area) = (self.mouth.bore, self.mouth.area());
        let curtain = (2.0 * area * det::sin(angle)).clamp(SLIT * area, area);
        let rho = density.max(1e-3);
        let chokes = (1.0 / (curtain * curtain) - 1.0 / (area * area)).max(0.0) / (NARROWS * NARROWS);
        let ways = chokes + (1.0 + self.mouth.loss) / (area * area);
        let out = det::sqrt(2.0 / (rho * ways));
        let spring = self.mouth.silencer / (GAMMA_EXHAUST * AIR * h);
        let comes = spring * self.behind + flow;
        // The root's own quadratic: spring x² + out x = comes, x = √p.
        let root = 2.0 * comes / (out + det::sqrt(out * out + 4.0 * spring * comes));
        let leaves = out * root;
        let past = (leaves - 0.5 * area * bore * rate).max(0.0);
        let shade = det::cos(angle);
        let jet = shade * (leaves / area - 0.5 * bore * rate * shade).max(0.0);
        (root * root, area * (0.5 * rho * past * past * chokes + density * jet * jet))
    }

    /// Steps it over `dt` s in `breath`, with gravity, less what its stack accelerates, `down` m/s² along the stack.
    pub fn step(&mut self, breath: &Breath, down: f64, dt: f64) {
        let (bore, mass) = (self.mouth.bore, self.mass);
        let inertia = mass * bore * bore / 3.0;
        let mean = breath.speed * 0.25 * PI * bore * bore;
        let h = (dt / f64::from(PARTS)).max(1e-9);
        self.struck = 0.0;
        for _ in 0..PARTS {
            let phase = self.phase + 2.0 * PI * breath.pulses.0 * h;
            self.phase = phase - 2.0 * PI * (phase / (2.0 * PI)).floor();
            let flow = mean * (1.0 + breath.pulses.1 * det::sin(self.phase)).max(0.0);
            let gas = (flow, breath.density);
            let (angle, rate) = self.swing;
            let over = |a: f64| {
                let turns = (a - angle) / h;
                let rubs = PIN.0 * PIN.1 * mass * down.abs() * turns / (turns.abs() + PIN.2);
                let lift = self.meets((a, turns), gas, h).1;
                inertia * (turns - rate) - h * (0.5 * bore * (lift - mass * down * det::cos(a)) - rubs)
            };
            let (mut low, mut high) = (0.0, WIDE);
            let end = if over(low) >= 0.0 {
                0.0
            } else if over(high) <= 0.0 {
                WIDE
            } else {
                for _ in 0..40 {
                    let middle = 0.5 * (low + high);
                    if over(middle) < 0.0 { low = middle } else { high = middle }
                }
                0.5 * (low + high)
            };
            let turns = (end - angle) / h;
            self.behind = self.meets((end, turns), gas, h).0;
            let stopped = end <= 0.0 || end >= WIDE;
            if stopped && angle > 0.0 && angle < WIDE {
                self.struck = self.struck.max(bore * rate.abs());
            }
            self.swing =
                (end, if stopped { -BOUNCE * rate.abs() * if end <= 0.0 { -1.0 } else { 1.0 } } else { turns });
        }
    }
}
