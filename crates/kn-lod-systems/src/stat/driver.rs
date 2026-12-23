//! A statistical vehicle's driver: the Intelligent Driver Model (Treiber, Hennecke & Helbing 2000, *Phys. Rev. E* 62,
//! 1805), a published car-following law. It is the driver, a controller; the vehicle's own forces decide what it gets.

use kn_units::{Meters, MetersPerSecond, MetersPerSecondSquared, Seconds};

/// A driver's car-following parameters.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Driver {
    /// The speed it wants on a free road.
    pub desired: MetersPerSecond,
    /// Its time headway.
    pub headway: Seconds,
    /// Its gap at a standstill.
    pub standstill: Meters,
    /// Its comfortable acceleration.
    pub accel: MetersPerSecondSquared,
    /// Its comfortable braking.
    pub brake: MetersPerSecondSquared,
}

impl Driver {
    /// The acceleration it asks for at speed `v`, with the vehicle ahead (if any) `gap` away and closing at
    /// `closing`: `a [1 − (v/v₀)⁴ − (s*/s)²]`, `s* = s₀ + v T + v Δv / (2 √(a b))`.
    #[must_use]
    pub fn wants(&self, v: f64, ahead: Option<(f64, f64)>) -> f64 {
        self.carried((v, v), ahead)
    }

    /// The same of one that a stream carries, going `through` it at one speed and at `v` over the ground: it wants its speed through the stream, and its time to the one ahead over the ground.
    pub(crate) fn carried(&self, (through, v): (f64, f64), ahead: Option<(f64, f64)>) -> f64 {
        let (a, b, v0) = (self.accel.value(), self.brake.value(), self.desired.value().max(1e-3));
        let free = 1.0 - libm::pow(through / v0, 4.0);
        let Some((gap, closing)) = ahead else { return a * free };
        let wanted =
            self.standstill.value() + (v * self.headway.value() + v * closing / (2.0 * libm::sqrt(a * b))).max(0.0);
        let s = gap.max(0.1);
        a * (free - (wanted / s) * (wanted / s))
    }

    /// The acceleration it asks for at speed `v` on a signalled way, the signal that must stop it (if any) `clear`
    /// metres on, over a step of `h` seconds: free as above, held to the speed from which its comfortable braking `b`
    /// still stops it at its standstill gap short of the signal once the step is gone, `v₁² / 2b = d − (v + v₁) h / 2`.
    #[must_use]
    pub fn signalled(&self, v: f64, clear: Option<f64>, h: f64) -> f64 {
        let free = self.wants(v, None);
        let Some(clear) = clear else { return free };
        let (b, d) = (self.brake.value(), (clear - self.standstill.value()).max(0.0));
        let half = 0.5 * b * h;
        let held = libm::sqrt((half * half + 2.0 * b * d - b * h * v).max(0.0)) - half;
        free.min((held.max(0.0) - v) / h)
    }
}
