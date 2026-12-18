//! The pendulum itself.

use kn_math::{DVec3, det};
use kn_units::Seconds;

/// Standard gravity, m/s² (ISO 80000-3).
pub const G: f64 = 9.806_65;

/// The lowest centre-of-mass height `ω` is taken at, m: a deep crouch (`person-body-balance.md` §2.1).
pub const LOWEST_HEIGHT: f64 = 0.35;

/// The pendulum's natural frequency `ω = √(g / z)`, rad/s, with `z` held at or above [`LOWEST_HEIGHT`]. Gravity's
/// size is `g` (the effective gravity on a moving support).
#[must_use]
pub fn omega(g: f64, z: f64) -> f64 {
    det::sqrt(det::max(g, 0.0) / det::max(z, LOWEST_HEIGHT))
}

/// The capture point `ξ = x + v / ω` of a centre of mass at `x` moving at `v`, relative to the support.
#[must_use]
pub fn capture_point(x: DVec3, v: DVec3, omega: f64) -> DVec3 {
    if omega > 0.0 { x + v / omega } else { x }
}

/// A point-mass pendulum on the support plane, stepped exactly over a step for a centre of pressure held through
/// it: `x(t) = p + (x₀ − p) cosh ωt + v₀/ω sinh ωt`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pendulum {
    /// The centre of mass's horizontal place.
    pub x: DVec3,
    /// Its horizontal velocity.
    pub v: DVec3,
    /// `ω`.
    pub omega: f64,
}

impl Pendulum {
    /// The capture point.
    #[must_use]
    pub fn capture_point(&self) -> DVec3 {
        capture_point(self.x, self.v, self.omega)
    }

    /// Advances by `dt` about the centre of pressure `p`.
    pub fn advance(&mut self, p: DVec3, dt: Seconds) {
        let wt = self.omega * dt.value();
        let (c, s) = (0.5 * (det::exp(wt) + det::exp(-wt)), 0.5 * (det::exp(wt) - det::exp(-wt)));
        let d = self.x - p;
        let x = p + d * c + self.v * (s / self.omega);
        let v = d * (self.omega * s) + self.v * c;
        self.x = x;
        self.v = v;
    }
}
