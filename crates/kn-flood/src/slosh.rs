//! A compartment's first sloshing mode as a damped oscillator (§6.2, item 3; HYDW-08b).
//!
//! Slosh is a resonance, not a lag. The first antisymmetric mode of water of depth `h` in a tank of width `B` has
//! `ω₁² = (π g / B) tanh(π h / B)` (H. N. Abramson, ed., *The Dynamic Behavior of Liquids in Moving Containers*,
//! NASA SP-106, 1966), a period of seconds for a ship's compartment, near a hull's own roll period.
//!
//! The mode's free surface is `η = β sin(π x / B)` across the tank (its centre at `x = 0`), and linear potential
//! flow gives its equation in the tank's axes. The tank's lateral acceleration `a` at the free surface's centre and
//! its roll `θ` (raising the `+x` wall) tilt the gravity it feels; its roll acceleration `θ̈` turns the water directly,
//! through the potential of a rotating rectangle (the Stokes–Joukowski potential, as in O. M. Faltinsen and A. N.
//! Timokha, *Sloshing*, Cambridge, 2009, whose modal method this follows). Projecting both on the mode:
//!
//! `β̈ + 2 ζ ω₁ β̇ + ω₁² β = −c₁ [ (ω₁²/g)(a + g θ) + 2 T θ̈ ]`, with `c₁ = 4B/π²`, `T = tanh(kh/2) tanh(kh)`,
//! `k = π/B`.
//!
//! Held still at a roll `θ`, `β = −c₁ θ`, the mode's share of the level free surface. The water's centre moves across
//! by `2 B β / (π² h)` for the mode, so only the mode's excess over that static share is added to the sounded centre
//! ([`crate::Sounding`]), which already holds the level surface exactly: in a steady heel the two agree, and in roll
//! the water lags, overshoots and, near `ω₁`, swings several times further than the hull rolls.
//!
//! The damping ratio `ζ` is each compartment's: frames, cargo and baffles damp a ship's compartment far more than a
//! smooth model tank. [`DAMPING`] is the default, a chosen value (`decisions.md` §296). Each step integrates the
//! oscillator exactly for the forcing held over the step, so it neither gains nor loses energy of its own.

use kn_math::det;
use kn_units::{Meters, MetersPerSecondSquared, Radians, RadiansPerSecondSquared, Seconds};

/// The default damping ratio of a compartment's first sloshing mode (chosen: `decisions.md` §296).
pub const DAMPING: f64 = 0.1;

/// A compartment's first sloshing mode across one horizontal direction.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Slosh {
    width: f64,
    depth: f64,
    damping: f64,
    /// The mode's amplitude `β`, m, and its rate, m/s.
    amplitude: f64,
    rate: f64,
}

/// What the tank does over a step, in its own axes across the mode.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Motion {
    /// The roll, raising the `+x` wall.
    pub roll: Radians,
    /// The roll's acceleration.
    pub roll_acceleration: RadiansPerSecondSquared,
    /// The lateral acceleration of the free surface's centre, toward `+x`.
    pub lateral: MetersPerSecondSquared,
}

impl Slosh {
    /// Still water `depth` deep in a tank `width` across, damped by `damping` of critical (kept in `[0, 0.99]`).
    #[must_use]
    pub fn new(width: Meters, depth: Meters, damping: f64) -> Self {
        Self {
            width: width.value().max(0.0),
            depth: depth.value().max(0.0),
            damping: damping.clamp(0.0, 0.99),
            amplitude: 0.0,
            rate: 0.0,
        }
    }

    /// A new width and depth as the water comes and goes, the mode's motion kept.
    pub fn resize(&mut self, width: Meters, depth: Meters) {
        self.width = width.value().max(0.0);
        self.depth = depth.value().max(0.0);
    }

    /// The first mode's natural frequency `ω₁`, rad/s, under `gravity`.
    #[must_use]
    pub fn frequency(&self, gravity: MetersPerSecondSquared) -> f64 {
        if self.width <= 0.0 {
            return 0.0;
        }
        let k = core::f64::consts::PI / self.width;
        det::sqrt(gravity.value() * k * det::tanh(k * self.depth))
    }

    /// The mode's amplitude `β`.
    #[must_use]
    pub fn amplitude(&self) -> Meters {
        Meters::new(self.amplitude)
    }

    /// The amplitude the mode holds at a steady `roll`: its share of the level free surface, `−c₁ θ`.
    #[must_use]
    pub fn level(&self, roll: Radians) -> Meters {
        Meters::new(-self.reach() * roll.value())
    }

    /// How far the water's centre has moved across beyond where the level surface puts it at `roll`, toward `+x`.
    #[must_use]
    pub fn shift(&self, roll: Radians) -> Meters {
        if self.depth <= 0.0 {
            return Meters::new(0.0);
        }
        let excess = self.amplitude - self.level(roll).value();
        let pi2 = core::f64::consts::PI * core::f64::consts::PI;
        Meters::new(2.0 * self.width * excess / (pi2 * self.depth))
    }

    /// One step of `dt` under `motion` held over it, and `gravity`.
    pub fn step(&mut self, motion: Motion, gravity: MetersPerSecondSquared, dt: Seconds) {
        let omega = self.frequency(gravity);
        if omega <= 0.0 {
            (self.amplitude, self.rate) = (0.0, 0.0);
            return;
        }
        let g = gravity.value();
        let kh = core::f64::consts::PI * self.depth / self.width;
        let turn = 2.0 * det::tanh(0.5 * kh) * det::tanh(kh);
        let tilt = motion.lateral.value() + g * motion.roll.value();
        let force = -self.reach() * (omega * omega / g * tilt + turn * motion.roll_acceleration.value());
        let held = force / (omega * omega);
        let (y, v) = (self.amplitude - held, self.rate);
        let zw = self.damping * omega;
        let wd = omega * det::sqrt(1.0 - self.damping * self.damping);
        let t = dt.value();
        let (decay, c, s) = (det::exp(-zw * t), det::cos(wd * t), det::sin(wd * t));
        self.amplitude = held + decay * (y * c + (v + zw * y) / wd * s);
        self.rate = decay * (v * c - (zw * v + omega * omega * y) / wd * s);
    }

    /// `c₁ = 4B/π²`.
    fn reach(&self) -> f64 {
        4.0 * self.width / (core::f64::consts::PI * core::f64::consts::PI)
    }
}

#[cfg(test)]
mod tests;
