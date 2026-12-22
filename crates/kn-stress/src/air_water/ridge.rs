//! AW5's ground and wind (`air-water.md` §5.1): a long ridge across the wind, shaped as the Witch of Agnesi
//! `h(x) = H L² / (L² + x²)`, and the wind over it from linear potential flow, the classic mountain-flow solution for
//! that shape (Queney, *The problem of air flow over mountains*, Bull. Amer. Meteor. Soc. 29, 1948; Smith, *The
//! influence of mountains on the atmosphere*, Adv. Geophys. 21, 1979, §2).
//!
//! A streamline that starts at height `y` far upwind is lifted by `η(X, y) = H L a / (a² + X²)`, `a = L + y`, `X` the
//! distance downwind of the crest. `η` is harmonic, so the flow `u = U (1 − ∂η/∂y)`, `w = U ∂η/∂X` is both
//! irrotational and divergence-free; at the ground it follows the ridge, it speeds up by `H/L` over the crest, and it
//! rises on the windward slope (the ridge lift that gliders soar in) and sinks on the lee one. A wind along the ridge
//! (z) is a uniform flow added to that one, and changes nothing else.

use kn_math::DVec3;

/// The ridge: its crest's place along x from the origin, m, its height `H` and its half-width `L`, m.
pub const RIDGE: (f64, f64, f64) = (2_500.0, 150.0, 500.0);
/// AW5's wind far upwind, m/s, along +x.
pub const WIND: f64 = 12.0;

/// A ridge laid from `origin` (its plain at the origin's height) in a wind far upwind of `wind` (level).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ridge {
    /// Where its x and its plain are measured from.
    pub origin: DVec3,
    /// The wind far upwind, world axes, m/s.
    pub wind: DVec3,
}

impl Ridge {
    /// The ground's height at `x`.
    #[must_use]
    pub fn ground(&self, x: f64) -> f64 {
        let (crest, height, half) = RIDGE;
        let d = x - self.origin.x - crest;
        self.origin.y + height * half * half / (half * half + d * d)
    }

    /// The way up from the ground at `x`.
    #[must_use]
    pub fn normal(&self, x: f64) -> DVec3 {
        let (crest, height, half) = RIDGE;
        let d = x - self.origin.x - crest;
        let across = half * half + d * d;
        DVec3::new(2.0 * height * half * half * d / (across * across), 1.0, 0.0).normalize_or(DVec3::Y)
    }

    /// The wind at `at`, m/s.
    #[must_use]
    pub fn wind(&self, at: DVec3) -> DVec3 {
        let (crest, height, half) = RIDGE;
        let x = at.x - self.origin.x - crest;
        let a = half + (at.y - self.origin.y).max(0.0);
        let d = a * a + x * x;
        let d2 = d * d;
        let lift_x = -2.0 * height * half * a * x / d2;
        let lift_y = height * half * (x * x - a * a) / d2;
        let across = self.wind.x;
        DVec3::new(across * (1.0 - lift_y), across * lift_x, self.wind.z)
    }
}
