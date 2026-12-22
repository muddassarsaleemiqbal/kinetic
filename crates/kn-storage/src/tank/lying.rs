//! A lying cylinder's liquid (`docs/decisions.md` §684): how much of it a tilted plane holds, and its sideways slosh.
//!
//! Between two verticals the cross-section below a height `h` is a circle's segment, `R² (φ − sin φ cos φ)` for the
//! half-angle `cos φ = 1 − h / R`, and its integral over the height is `R³ (sin φ − φ cos φ − sin³ φ / 3)`, so what a
//! plane holds along the barrel, its height rising straight along it, is exact. Its centre lies `b³ / 12 A` below the
//! axis, `b` the surface's breadth and `A` the segment.
//!
//! **Slosh.** A round wall presses only through its axis, so sideways the liquid swings in it as a pendulum does, all of
//! it. Its first mode's `ω² R / g` runs from 1 for a film to 1.3557 half full (Lamb, *Hydrodynamics*, 6th ed., §259; P.
//! McIver, *J. Fluid Mech.* 201, 1989) and past any bound as it fills. The values between were worked here from the
//! potential flow by Ritz's method on twenty harmonic polynomials, and the fit below keeps to them within 0.12 % up to
//! 95 % of its height. The sloshing mass is what tilts the surface as far as the liquid tilts at rest,
//! `m₁ = m ω² d / g`, `d` its centre's depth under the axis.

use core::f64::consts::PI;

use kn_math::DVec3;
use kn_math::det::{acos, clamp, cos, max, min, sin, sqrt};

/// The fit's coefficients: `ω² R / g = (1 + Σ cₖ xᵏ) / √(1 − x)`, `x` the depth over the diameter.
const FIT: [f64; 5] = [-0.088_955, -0.104_452, 0.509_360, -0.753_891, 0.413_866];
/// The fill, by height, past which the fit is held.
const FULL: f64 = 0.95;
/// The smallest share of a plane's normal across the barrel's axis it is worked from.
const STEEPEST: f64 = 1e-9;
/// Halvings that find a level.
const HALVINGS: u32 = 60;

/// A segment `h` deep in a circle of radius `r`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Segment {
    /// Its area.
    pub(super) area: f64,
    /// Its surface's breadth.
    pub(super) breadth: f64,
    /// Its centre's depth below the circle's.
    pub(super) under: f64,
}

/// The half-angle a segment `h` deep spans.
fn half(h: f64, r: f64) -> f64 {
    acos(clamp(1.0 - h / r, -1.0, 1.0))
}

fn area(phi: f64, r: f64) -> f64 {
    r * r * (phi - sin(phi) * cos(phi))
}

/// The area's integral over the height from the bottom to `h`.
fn stack(h: f64, r: f64) -> f64 {
    if h <= 0.0 {
        return 0.0;
    }
    let phi = half(h, r);
    let s = sin(phi);
    r * r * r * (s - phi * cos(phi) - s * s * s / 3.0) + PI * r * r * max(h - 2.0 * r, 0.0)
}

/// The segment that holds `area` in a circle of radius `r`, and how deep it is.
pub(super) fn segment(held: f64, r: f64) -> (Segment, f64) {
    let (mut lo, mut hi) = (0.0, PI);
    for _ in 0..HALVINGS {
        let mid = 0.5 * (lo + hi);
        if area(mid, r) < held { lo = mid } else { hi = mid }
    }
    let phi = 0.5 * (lo + hi);
    let (area, breadth) = (area(phi, r), 2.0 * r * sin(phi));
    let under = if area > 1e-12 * r * r { breadth * breadth * breadth / (12.0 * area) } else { r };
    (Segment { area, breadth, under: min(under, r) }, r * (1.0 - cos(phi)))
}

/// What the plane `n · p = d` holds of a barrel of length and diameter `size.x` and `size.y`, on the side its normal
/// points away from.
pub fn volume(n: DVec3, d: f64, size: DVec3) -> f64 {
    let (long, r) = (size.x, 0.5 * size.y);
    // Across the axis the plane stands off it by `(d − n_x x) / n_r`, whichever way it leans.
    let across = max(sqrt(n.y * n.y + n.z * n.z), STEEPEST);
    let (at, slope) = (d / across + r, -n.x / across);
    let [low, high] = [-0.5 * long, 0.5 * long].map(|x| at + slope * x);
    if (high - low).abs() < 1e-9 * r {
        return area(half(0.5 * (low + high), r), r) * long;
    }
    (stack(high, r) - stack(low, r)) / slope
}

/// The offset of the plane of normal `n` that holds `liquid` in a barrel of `size`.
pub(super) fn level(n: DVec3, liquid: f64, size: DVec3) -> f64 {
    let far = 0.5 * (size.x * n.x.abs() + size.y * sqrt(n.y * n.y + n.z * n.z));
    let (mut lo, mut hi) = (-far, far);
    for _ in 0..HALVINGS {
        let mid = 0.5 * (lo + hi);
        if volume(n, mid, size) < liquid { lo = mid } else { hi = mid }
    }
    0.5 * (lo + hi)
}

/// `ω² R / g` of the first sideways mode, `fill` the depth over the diameter.
pub(super) fn swing(fill: f64) -> f64 {
    let x = clamp(fill, 0.0, FULL);
    let poly = FIT.iter().rev().fold(0.0, |sum, c| (sum + c) * x);
    (1.0 + poly) / sqrt(1.0 - x)
}
