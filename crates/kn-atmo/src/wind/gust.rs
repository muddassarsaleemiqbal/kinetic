//! Discrete "1 − cos" gusts (MIL-F-8785C, 1980, §3.7.2.1; EASA CS-23.333): `v(s) = (U / 2)(1 − cos(π s / H))` for
//! `0 ≤ s ≤ 2 H`, where `s` is how far the packet's front has passed the point. The packet advects with the wind, so a
//! wide wing or a boom meets it tip first (§3.2).

use kn_math::DVec3;
use kn_units::{Meters, MetersPerSecond, Seconds};

/// The shortest and longest gust gradient distance (MIL-F-8785C §3.7.2.1), m.
const GRADIENT: (f64, f64) = (9.0, 107.0);

/// One gust packet, advecting along `axis`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GustPacket {
    /// Where the packet's front stood at `start`.
    pub front: DVec3,
    /// The unit direction it travels (horizontal).
    pub axis: DVec3,
    /// How fast it travels.
    pub speed: MetersPerSecond,
    /// When its front stood at `front`.
    pub start: Seconds,
    /// Its gradient distance `H`, clamped to 9–107 m: peak at `H` past the front, gone at `2 H`.
    pub gradient: Meters,
    /// The gust velocity at its peak, `U`.
    pub peak: DVec3,
}

impl GustPacket {
    /// The gust at `point` at time `now`.
    #[must_use]
    pub fn at(&self, point: DVec3, now: Seconds) -> DVec3 {
        let h = kn_math::det::clamp(self.gradient.value(), GRADIENT.0, GRADIENT.1);
        let travelled = self.speed.value() * (now.value() - self.start.value());
        let s = travelled - (point - self.front).dot(self.axis);
        if !(0.0..=2.0 * h).contains(&s) {
            return DVec3::ZERO;
        }
        self.peak * (0.5 * (1.0 - kn_math::det::cos(core::f64::consts::PI * s / h)))
    }
}
