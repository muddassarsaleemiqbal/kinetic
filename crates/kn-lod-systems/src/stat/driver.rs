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
        let (a, b, v0) = (self.accel.value(), self.brake.value(), self.desired.value().max(1e-3));
        let free = 1.0 - libm::pow(v / v0, 4.0);
        let Some((gap, closing)) = ahead else { return a * free };
        let wanted =
            self.standstill.value() + (v * self.headway.value() + v * closing / (2.0 * libm::sqrt(a * b))).max(0.0);
        let s = gap.max(0.1);
        a * (free - (wanted / s) * (wanted / s))
    }
}
