//! AW5's ground and wind (`air-water.md` §5.1): a long ridge across the wind, shaped as the Witch of Agnesi
//! `h(x) = H L² / (L² + x²)`, and the wind over it from linear potential flow, the classic mountain-flow solution for
//! that shape (Queney, *The problem of air flow over mountains*, Bull. Amer. Meteor. Soc. 29, 1948; Smith, *The
//! influence of mountains on the atmosphere*, Adv. Geophys. 21, 1979, §2).
//!
//! A streamline that starts at height `y` far upwind is lifted by `η(X, y) = H L a / (a² + X²)`, `a = L + y`, `X` the
//! distance downwind of the crest. `η` is harmonic, so the flow `u = U (1 − ∂η/∂y)`, `w = U ∂η/∂X` is both
//! irrotational and divergence-free; at the ground it follows the ridge, it speeds up by `H/L` over the crest, and it
//! rises on the windward slope (the ridge lift that gliders soar in) and sinks on the lee one.

use kn_math::DVec3;

/// The ridge: its crest's place along the wind (x), m, its height `H` and its half-width `L`, m.
pub const RIDGE: (f64, f64, f64) = (2_500.0, 150.0, 500.0);
/// The wind far upwind, m/s, along +x.
pub const WIND: f64 = 12.0;

/// The ground's height at `x`.
#[must_use]
pub fn ground(x: f64) -> f64 {
    let (crest, height, half) = RIDGE;
    let d = x - crest;
    height * half * half / (half * half + d * d)
}

/// The wind at `at` (world axes; height above the plain is y, the wind along +x), m/s.
#[must_use]
pub fn wind(at: DVec3) -> DVec3 {
    let (crest, height, half) = RIDGE;
    let x = at.x - crest;
    let a = half + at.y.max(0.0);
    let d = a * a + x * x;
    let d2 = d * d;
    let lift_x = -2.0 * height * half * a * x / d2;
    let lift_y = height * half * (x * x - a * a) / d2;
    DVec3::new(WIND * (1.0 - lift_y), WIND * lift_x, 0.0)
}
